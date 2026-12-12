"""Keyboard teleop script: key mapping, continuous stepping, and the real bridge driven from the Qt window."""

import importlib.util
import json
import math
import os
from pathlib import Path
import socket
import threading
import time
from unittest.mock import patch

os.environ["QT_QPA_PLATFORM"] = "offscreen"  # must be set before QApplication is created

import cv2
import numpy as np
import pytest

pytest.importorskip("rclpy")
pytest.importorskip("PyQt5")

from PyQt5.QtCore import Qt
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication
from queue import Queue
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
import zmq

from lekiwi_ros2_bridge.bridge_node import BridgeNode
from lekiwi_ros2_bridge.freshness import stamp, unpack_command
from lekiwi_ros2_bridge.core import POSITION_KEYS, VELOCITY_KEYS

SCRIPT = Path(__file__).resolve().parents[3] / "scripts" / "keyboard_teleop.py"
spec = importlib.util.spec_from_file_location("lekiwi_keyboard_teleop", SCRIPT)
kt = importlib.util.module_from_spec(spec)
spec.loader.exec_module(kt)

TICK = 0.025  # the script's QTimer period
ARM_STEP = pytest.approx(math.degrees(kt.ARM_SPEED * TICK))  # 0.75 degrees per tick
GRIPPER_STEP = pytest.approx(kt.GRIPPER_SPEED * TICK)  # 1.5 units per tick
LEAD = math.degrees(kt.ARM_SPEED * kt.LEAD_TIME)  # the goal's lead over the measured position at 30 deg/s


class Recorder:
    def __init__(self, owner, name):
        self.owner, self.name = owner, name

    def publish(self, message):
        getattr(self.owner, self.name).append(message)


class FakeNode:
    """The attributes and calls that apply_held_keys and move_arm use; move_arm is the real one."""

    def __init__(self, ready=True, invert=(), capped=True, arm_speed=kt.ARM_SPEED):
        self.base_speed, self.turn_speed, self.arm_speed = 0.05, 0.2, arm_speed
        self.invert = frozenset(invert)
        self.capped = capped
        self.lead = min(max(arm_speed * kt.LEAD_TIME, kt.LEAD_MIN), kt.LEAD_MAX)
        self.base_moving, self.ready = False, ready
        self.limits = {name: math.radians(60) for name in kt.JOINTS}
        self.positions, self.gripper_position = {}, None
        self.tick_at = 1.0 - TICK  # one tick before the fake clock starts, like a window that is already running
        self.targets, self.sent = {}, {}
        self.velocities, self.arm_goals, self.gripper_goals = [], [], []
        self.arm, self.gripper = Recorder(self, "arm_goals"), Recorder(self, "gripper_goals")

    def controls_ready(self):
        return self.ready

    def send_velocity(self, x=0.0, y=0.0, turn=0.0):
        self.velocities.append((x, y, turn))

    start = kt.KeyboardTeleop.start
    track = kt.KeyboardTeleop.track
    ramp = kt.KeyboardTeleop.ramp

    def move_arm(self, directions, dt):
        kt.KeyboardTeleop.move_arm(self, directions, dt)


class Clock:
    def __init__(self, now=1.0):
        self.now = now

    def __call__(self):
        return self.now


def run(node, keys, beats, clock):
    """Hold `keys` for `beats` ticks of 25 ms on a fake clock."""
    for _ in range(beats):
        kt.apply_held_keys(node, set(keys))
        clock.now += TICK


def arm_degrees(node):
    """(joint, degrees) of every arm goal sent so far."""
    return [(goal.name[0], pytest.approx(math.degrees(goal.position[0]))) for goal in node.arm_goals]


def arm_speeds(node):
    """The speed (rad/s) sent with every arm goal."""
    return [list(goal.velocity) for goal in node.arm_goals]


def gripper_values(node):
    return [pytest.approx(message.data) for message in node.gripper_goals]


def test_held_key_drives_until_released_and_the_key_set_matches_the_sim():
    node = FakeNode()
    clock = Clock()
    with patch.object(kt, "monotonic", side_effect=clock):
        run(node, {"w"}, 1, clock)
        run(node, {"w"}, 1, clock)
        run(node, set(), 1, clock)
    assert node.velocities == [(0.05, 0.0, 0.0), (0.05, 0.0, 0.0), (0.0, 0.0, 0.0)]
    assert node.arm_goals == [] and not node.base_moving
    # Base keys from local_teleop.py; arm keys from lekiwi_teleoperate ArmTeleop.ARM_TELEOP_KEYS.
    assert kt.MOTION_KEYS == set("wasdzxtgyhujikolp;")
    assert kt.ARM_KEYS == {
        "shoulder_pan": ("g", "t"),
        "shoulder_lift": ("y", "h"),
        "elbow_flex": ("u", "j"),
        "wrist_flex": ("i", "k"),
        "wrist_roll": ("o", "l"),
        "gripper": ("p", ";"),
    }


def test_base_directions_and_diagonal_speed_limit():
    node = FakeNode()
    clock = Clock()
    with patch.object(kt, "monotonic", side_effect=clock):
        run(node, {"w", "a", "z"}, 1, clock)
        x, y, turn = node.velocities[-1]
        assert x > 0 and y > 0 and turn == 0.2 and math.hypot(x, y) == pytest.approx(0.05)
        run(node, {"s", "d", "x"}, 1, clock)
    assert node.velocities[-1][0] < 0 and node.velocities[-1][1] < 0 and node.velocities[-1][2] == -0.2


def test_releasing_elbow_and_gripper_cancels_the_outstanding_goal():
    node = FakeNode()
    clock = Clock()
    node.positions = {"elbow_flex": 0.0}
    node.gripper_position = 50.0
    with patch.object(kt, "monotonic", side_effect=clock):
        run(node, {"u", "p"}, 2, clock)
        node.positions["elbow_flex"] = math.radians(2.0)
        node.gripper_position = 51.0
        run(node, set(), 1, clock)
        assert arm_degrees(node)[-1] == ("elbow_flex", 2.0)
        assert gripper_values(node)[-1] == 51.0
        counts = len(node.arm_goals), len(node.gripper_goals)
        run(node, set(), 3, clock)
        assert (len(node.arm_goals), len(node.gripper_goals)) == counts


def test_space_or_focus_loss_stop_an_active_arm_and_base():
    node = FakeNode()
    clock = Clock()
    node.positions = {"wrist_flex": 0.0}
    keys = {"w", "i"}
    with patch.object(kt, "monotonic", side_effect=clock):
        kt.apply_held_keys(node, keys)
        node.positions["wrist_flex"] = math.radians(1.0)
        kt.clear_controls(node, keys)
    assert keys == set()
    assert arm_degrees(node)[-1] == ("wrist_flex", 1.0)
    assert node.velocities[-1] == (0.0, 0.0, 0.0)


def test_arm_pairs_follow_the_sim_and_invert_flips_a_joint():
    # The first key of each tuple increases its joint in the Ekumen controller.
    for name, (positive, negative) in kt.ARM_KEYS.items():
        node = FakeNode(capped=False)
        clock = Clock()
        with patch.object(kt, "monotonic", side_effect=clock):
            node.positions = {name: 0.0}
            node.gripper_position = 50.0
            run(node, {positive}, 2, clock)
            run(node, {negative}, 1, clock)
        if name == "gripper":
            assert gripper_values(node) == [51.5, 53.0, 48.5], name
        else:
            assert arm_degrees(node) == [(name, ARM_STEP), (name, 2 * 0.75), (name, -0.75)], name
            assert node.velocities == []
    node = FakeNode(invert={"shoulder_pan"}, capped=False)
    clock = Clock()
    node.positions = {"shoulder_pan": 0.0}
    with patch.object(kt, "monotonic", side_effect=clock):
        run(node, {"g"}, 1, clock)
    assert arm_degrees(node) == [("shoulder_pan", -0.75)]


def test_opposite_keys_cancel_and_lost_feedback_stops_everything():
    node = FakeNode()
    clock = Clock()
    node.positions = {"elbow_flex": 0.0}
    with patch.object(kt, "monotonic", side_effect=clock):
        run(node, {"w", "s", "i", "k"}, 1, clock)
        assert node.velocities == [] and node.arm_goals == []
        run(node, {"w", "u"}, 1, clock)
        node.ready = False
        run(node, {"w", "u"}, 1, clock)
    assert node.velocities == [(0.05, 0.0, 0.0), (0.0, 0.0, 0.0)] and not node.base_moving
    assert len(node.arm_goals) == 1 and node.targets == {}, "A held joint restarts from the measured position"


def test_held_joint_moves_at_a_constant_speed_and_its_goal_never_runs_away():
    node = FakeNode(capped=False)
    clock = Clock()
    node.positions = {"elbow_flex": math.radians(10.0)}
    with patch.object(kt, "monotonic", side_effect=clock):
        # The measured position does not move (the servo is blocked): the goal stops 6 degrees ahead.
        run(node, {"u"}, 10, clock)
        assert arm_degrees(node) == [("elbow_flex", 10.0 + 0.75 * i) for i in range(1, 9)] + [("elbow_flex", 16.0)] * 2
        # The servo caught up: the goal moves on, still at most 6 degrees ahead.
        node.positions = {"elbow_flex": math.radians(15.0)}
        run(node, {"u"}, 1, clock)
        assert arm_degrees(node)[-1] == ("elbow_flex", 16.75)
        # Direction reversed while still held: restart from the measured position, no jump.
        run(node, {"j"}, 1, clock)
        assert arm_degrees(node)[-1] == ("elbow_flex", 14.25)
        # Releasing emits one stop target at the measured position.
        run(node, set(), 3, clock)
        assert len(node.arm_goals) == 13 and "elbow_flex" not in node.targets
        assert arm_degrees(node)[-1] == ("elbow_flex", 15.0)


def test_speed_capped_goal_leads_the_measured_position_and_carries_the_speed():
    """Default mode: the servo is told the speed, the goal sits one lead ahead and follows the joint."""
    node = FakeNode()
    clock = Clock()
    node.positions = {"elbow_flex": math.radians(10.0)}
    with patch.object(kt, "monotonic", side_effect=clock):
        run(node, {"u"}, 3, clock)
        # One lead ahead from the first tick on; a blocked joint leaves the goal where it is.
        assert arm_degrees(node) == [("elbow_flex", 10.0 + LEAD)] * 3
        assert arm_speeds(node) == [[kt.ARM_SPEED]] * 3, "The speed (rad/s) travels with the goal"
        # The joint moves 30 degrees per second: the goal moves with it, always one lead ahead.
        node.positions = {"elbow_flex": math.radians(10.75)}
        run(node, {"u"}, 1, clock)
        assert arm_degrees(node)[-1] == ("elbow_flex", 10.75 + LEAD)
        # Encoder noise or a sag does not pull the goal back while the key is held.
        node.positions = {"elbow_flex": math.radians(9.0)}
        run(node, {"u"}, 1, clock)
        assert arm_degrees(node)[-1] == ("elbow_flex", 10.75 + LEAD)
        # Releasing cancels the lead even when the motor is speed-capped.
        run(node, set(), 3, clock)
        assert len(node.arm_goals) == 6 and "elbow_flex" not in node.targets
        assert arm_degrees(node)[-1] == ("elbow_flex", 9.0)


def test_pressing_again_advances_from_the_stopped_position():
    """The canceled goal never carries over to the next key press."""
    for capped in (True, False):
        node = FakeNode(capped=capped)
        clock = Clock()
        node.positions = {"shoulder_lift": 0.0}
        with patch.object(kt, "monotonic", side_effect=clock):
            run(node, {"y"}, 8, clock)
            last = math.degrees(node.arm_goals[-1].position[0])
            node.positions = {"shoulder_lift": math.radians(last - 3.0)}
            run(node, set(), 1, clock)
            assert "shoulder_lift" not in node.targets
            assert arm_degrees(node)[-1] == ("shoulder_lift", last - 3.0)
            run(node, {"y"}, 1, clock)
            again = math.degrees(node.arm_goals[-1].position[0])
            assert again == pytest.approx(last - 3.0 + (LEAD if capped else 0.75))
            # The opposite key still starts from the measured position.
            run(node, {"h"}, 1, clock)
            assert arm_degrees(node)[-1] == ("shoulder_lift", pytest.approx(last - 3.0 - (LEAD if capped else 0.75)))
            # A previous goal far from the joint (moved by hand) is not picked up again.
            node.positions = {"shoulder_lift": math.radians(last - 40.0)}
            run(node, set(), 1, clock)
            run(node, {"y"}, 1, clock)
            start = last - 40.0 + (LEAD if capped else 0.75)
            assert arm_degrees(node)[-1] == ("shoulder_lift", pytest.approx(start))


def test_lead_scales_with_the_requested_speed():
    for speed, lead in ((10.0, 4.0), (30.0, 6.0), (45.0, 9.0), (90.0, 10.0)):
        node = FakeNode(arm_speed=math.radians(speed))
        node.positions = {"wrist_flex": 0.0}
        run(node, {"i"}, 1, Clock())
        assert math.degrees(node.arm_goals[-1].position[0]) == pytest.approx(lead), speed


def test_speed_capped_goals_stop_at_the_limit_and_come_back_from_beyond_it():
    node = FakeNode()
    clock = Clock()
    node.limits["wrist_roll"] = math.radians(4.0)
    with patch.object(kt, "monotonic", side_effect=clock):
        node.positions = {"wrist_roll": 0.0}
        run(node, {"o"}, 4, clock)
        # The limit is within reach: the goal stops exactly there, and nothing more is sent while O is held.
        assert arm_degrees(node) == [("wrist_roll", 4.0)]
        # Measured 10 degrees beyond its range: pressing further out sends nothing.
        node.positions = {"wrist_roll": math.radians(70.0)}
        node.sent = {"wrist_roll": math.radians(70.0)}  # what the bridge last forwarded
        run(node, {"o"}, 3, clock)
        assert len(node.arm_goals) == 1
        # Coming back: one lead at a time, never past the limit.
        run(node, {"l"}, 2, clock)
        assert arm_degrees(node)[-2:] == [("wrist_roll", 64.0), ("wrist_roll", 64.0)]
        node.positions = {"wrist_roll": math.radians(58.0)}
        run(node, {"l"}, 1, clock)
        assert arm_degrees(node)[-1] == ("wrist_roll", 52.0)
        # No measured position: nothing is commanded for that joint.
        node.positions = {}
        run(node, {"l"}, 1, clock)
        assert len(node.arm_goals) == 4


def test_without_the_speed_limit_the_goal_carries_no_speed():
    node = FakeNode(capped=False)
    node.positions = {"elbow_flex": 0.0}
    run(node, {"u"}, 2, Clock())
    assert arm_speeds(node) == [[0.0], [0.0]]


def test_joints_stop_at_the_limit_and_can_come_back_from_beyond_it():
    node = FakeNode(capped=False)
    clock = Clock()
    node.limits["wrist_roll"] = math.radians(6.0)
    with patch.object(kt, "monotonic", side_effect=clock):
        node.positions = {"wrist_roll": 0.0}
        run(node, {"o"}, 20, clock)
        roll = [math.degrees(goal.position[0]) for goal in node.arm_goals]
        # 0.75 degrees per tick up to the limit; rounding may repeat the limit value once, never more.
        assert roll == sorted(roll) and max(roll) == pytest.approx(6.0) and 8 <= len(roll) <= 9
        assert all(b - a == pytest.approx(0.75) for a, b in zip(roll, roll[1:]) if b - a > 1e-6)
        run(node, {"l"}, 1, clock)
        assert arm_degrees(node)[-1] == ("wrist_roll", -0.75)
        sent = len(node.arm_goals)
        # Measured 10 degrees beyond its range: pressing further out sends nothing, coming back is allowed.
        node.positions = {"wrist_roll": math.radians(70.0)}
        run(node, {"o"}, 3, clock)
        assert len(node.arm_goals) == sent
        run(node, {"l"}, 2, clock)
        assert arm_degrees(node)[-2:] == [("wrist_roll", 69.25), ("wrist_roll", 68.5)]
        # No measured position: nothing is commanded for that joint.
        node.positions = {}
        run(node, {"l"}, 1, clock)
        assert len(node.arm_goals) == sent + 2


def test_gripper_needs_a_valid_measured_position_and_stops_at_its_ends():
    node = FakeNode()
    clock = Clock()
    with patch.object(kt, "monotonic", side_effect=clock):
        run(node, {"p"}, 2, clock)
        assert gripper_values(node) == []
        node.gripper_position = 150.0
        run(node, {"p"}, 1, clock)
        assert gripper_values(node) == []
        node.gripper_position = 98.0
        run(node, {"p"}, 3, clock)
        assert gripper_values(node) == [99.5, 100.0]
        node.gripper_position = 100.0
        run(node, {";"}, 2, clock)
    assert gripper_values(node) == [99.5, 100.0, 98.5, 97.0]


def test_a_stalled_window_does_not_make_the_goal_jump():
    node = FakeNode(capped=False)
    clock = Clock()
    node.positions = {"elbow_flex": 0.0}
    with patch.object(kt, "monotonic", side_effect=clock):
        run(node, {"u"}, 1, clock)
        clock.now += 5.0  # the window froze for five seconds
        run(node, {"u"}, 1, clock)
    assert arm_degrees(node) == [("elbow_flex", 0.75), ("elbow_flex", 3.75)], "At most 0.1 s of motion per tick"


def test_readout_shows_the_measured_angle_and_flags_a_joint_outside_its_range():
    node = FakeNode()
    node.positions = {"elbow_flex": math.radians(-12.4), "wrist_roll": math.radians(70)}
    node.gripper_position = 53.0
    assert kt.joint_text(node, "elbow_flex") == "肘部\n-12°（范围 ±60°）"
    assert kt.joint_text(node, "wrist_roll") == "腕拧转\n+70°（范围 ±60°）\n已超出范围，只能往回走"
    assert kt.joint_text(node, "gripper") == "夹爪\n53 / 100"
    assert kt.joint_text(node, "shoulder_pan") == "肩摆\n没有反馈"


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def test_window_keys_reach_the_real_bridge_and_release_stops_everything():
    """Qt key events -> ROS topics -> Controller -> ZeroMQ action; the host echoes commands back."""
    port_names = [
        "command_port",
        "observation_port",
        "record_command_port",
        "record_observation_port",
        "policy_command_port",
        "policy_observation_port",
    ]
    ports = [free_port() for _ in port_names]
    stop, received, ready = threading.Event(), Queue(), threading.Event()

    def host():
        ctx = zmq.Context()
        command, obs = ctx.socket(zmq.PULL), ctx.socket(zmq.PUSH)
        command.bind(f"tcp://127.0.0.1:{ports[0]}")
        obs.bind(f"tcp://127.0.0.1:{ports[1]}")
        obs.setsockopt(zmq.SNDHWM, 2)
        state = dict(zip(POSITION_KEYS, [0.0, 0.0, 0.0, 0.0, 0.0, 50.0]))
        state.update({"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0})
        # The host keeps the last goal of every joint; the servos run to it at no more than the action's cap.
        goals, speed, previous = dict(state), 0.0, time.monotonic()
        jpeg = cv2.imencode(".jpg", np.zeros((16, 16, 3), dtype=np.uint8))[1].tobytes()
        ready.set()
        try:
            while not stop.is_set():
                while command.poll(0):
                    action, _ = unpack_command(command.recv_json(), .5)
                    received.put(action)
                    speed = action.get("arm_goal_speed", 0.0)
                    goals.update({k: v for k, v in action.items() if k in POSITION_KEYS})
                    state.update({k: action[k] for k in VELOCITY_KEYS if k in action})
                now = time.monotonic()
                for key in POSITION_KEYS[:-1]:
                    step = speed * (now - previous) if speed else float("inf")
                    state[key] += max(-step, min(step, goals[key] - state[key]))
                state[POSITION_KEYS[-1]] = goals[POSITION_KEYS[-1]]
                previous = now
                try:
                    header = json.dumps(state | {"_cams": ["front", "wrist"], "_lekiwi": stamp()}).encode()
                    obs.send_multipart([header, jpeg, jpeg], zmq.NOBLOCK)
                except zmq.Again:
                    pass
                stop.wait(0.015)
        finally:
            command.close(0)
            obs.close(0)
            ctx.term()

    thread = threading.Thread(target=host)
    thread.start()
    assert ready.wait(2.0)
    rclpy.init()
    bridge = BridgeNode(parameter_overrides=[Parameter(n, value=v) for n, v in zip(port_names, ports)])
    executor = SingleThreadedExecutor()
    executor.add_node(bridge)
    node = kt.KeyboardTeleop({name: math.radians(60) for name in kt.JOINTS})
    node.limits["wrist_roll"] = math.radians(6.0)
    app = QApplication.instance() or QApplication([])
    window = kt.ControlWindow(node)
    window.show()

    def pump(seconds):
        """25 ms ticks like the script's QTimer: spin the bridge, process Qt events, run one update."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            tick_end = time.monotonic() + 0.025
            while time.monotonic() < tick_end:
                executor.spin_once(timeout_sec=0.004)
            app.processEvents()
            window.update_control()

    def until(predicate, timeout=6.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            pump(0.05)
            if predicate():
                return
        pytest.fail("Timed out waiting for the keyboard teleop result")

    def take_actions():
        items = []
        while not received.empty():
            items.append(received.get())
        return items

    def hold(key):
        return getattr(Qt, "Key_" + key.upper()) if key.isalnum() else Qt.Key_Semicolon

    def held(key, seconds):
        """Press, keep held for `seconds`, release: -> (actions while held, actions after release)."""
        QTest.keyPress(window, hold(key))
        pump(seconds)
        during = take_actions()
        assert key.upper() in window.held.text(), "The window names the held key"
        QTest.keyRelease(window, hold(key))
        pump(0.3)
        after = take_actions()
        assert window.held.text() == "当前没有按键", "The window shows that nothing is held"
        return during, after

    def flat(axis, actions):
        # A tick sent before the key's command reached the bridge carries no arm goal yet.
        return [a[axis] for a in actions if axis in a]

    try:
        until(node.controls_ready)
        assert window.isActiveWindow()
        assert take_actions() == [], "Nothing moves before a key is pressed"
        assert window.readout["elbow_flex"].text().startswith("肘部\n+0°")

        during, after = held("w", 0.3)
        assert len(during) >= 5 and flat("x.vel", during[1:]) == pytest.approx([0.05] * (len(during) - 1)), "W repeats"
        # A tick or two with the speed that was already in flight when W was released may still arrive.
        assert len(after) >= 4 and set(flat("x.vel", after[2:])) == {0.0}, "Releasing W stops"
        assert all(set(a) == {"x.vel", "y.vel", "theta.vel"} for a in during[1:] + after), "No arm goal from a base key"

        # U for half a second: the elbow runs at the 30 deg/s the key asks the servos for, then holds.
        during, after = held("u", 0.55)
        elbow = flat("arm_elbow_flex.pos", during)
        assert len(elbow) >= 10 and elbow == sorted(elbow), "The elbow goal never goes back"
        # The first goal is one lead ahead of the joint; then it moves with the joint, 30 degrees per second.
        assert 0 < elbow[0] <= LEAD + 1.0, elbow[0]
        assert all(0 <= b - a <= 3.0 for a, b in zip(elbow, elbow[1:])), "Continuous motion, no jumps"
        assert 15.0 <= elbow[-1] <= 24.0, "30 degrees per second for about half a second, plus the 6 degree lead"
        speeds = flat("arm_goal_speed", during)
        assert speeds and speeds == pytest.approx([30.0] * len(speeds)), "The arm goals ask the host for 30 deg/s"
        stopped_elbow = flat("arm_elbow_flex.pos", after)[-1]
        assert 10.0 < stopped_elbow < elbow[-1], "Releasing the key cancels the lead"
        assert flat("arm_elbow_flex.pos", after[2:]) == pytest.approx([stopped_elbow] * (len(after) - 2))
        assert node.positions["elbow_flex"] == pytest.approx(math.radians(stopped_elbow), abs=math.radians(0.5)), (
            "The servo holds the measured stop position"
        )
        assert all(
            set(a) <= {"arm_elbow_flex.pos", "arm_goal_speed", "x.vel", "y.vel", "theta.vel"} for a in during
        ), "Only the elbow"
        assert window.readout["elbow_flex"].text().startswith(f"肘部\n+{stopped_elbow:.0f}°")

        # The gripper moves the same way: 60 units per second, 1.5 per tick.
        during, _ = held("p", 0.3)
        grip = flat("arm_gripper.pos", during)
        assert len(grip) >= 5 and grip == sorted(grip) and 62.0 <= grip[-1] <= 74.0, "60 units per second"
        assert all(0 <= b - a <= 6.0 for a, b in zip(grip, grip[1:]))

        during, after = held("o", 0.9)
        roll = flat("arm_wrist_roll.pos", during + after)
        assert roll and roll == sorted(roll) and roll[-1] == pytest.approx(6.0), "A held joint stops at its limit"
        assert max(b - a for a, b in zip(roll, roll[1:])) <= 3.0
        assert flat("arm_elbow_flex.pos", after) == pytest.approx([stopped_elbow] * len(after)), "The elbow still holds"


        # Space stops the base while W is still held.
        QTest.keyPress(window, Qt.Key_W)
        pump(0.2)
        take_actions()
        QTest.keyClick(window, Qt.Key_Space)
        pump(0.2)
        assert take_actions()[-1]["x.vel"] == 0.0

        # Focus lost while W is still held; W stays cleared, and the base stays still after the window is back.
        QTest.keyPress(window, Qt.Key_W)
        pump(0.2)
        assert take_actions()[-1]["x.vel"] == pytest.approx(0.05)
        window.hide()
        pump(0.3)
        assert take_actions()[-1]["x.vel"] == 0.0
        window.show()
        # The offscreen plugin never re-activates a window; a desktop window manager would.
        QApplication.setActiveWindow(window)
        pump(0.3)
        assert window.isActiveWindow() and take_actions()[-1]["x.vel"] == 0.0
        QTest.keyRelease(window, Qt.Key_W)

        during, after = held("d", 0.3)  # D is sideways to the right, like the sim: negative y.
        assert len(during) >= 5 and flat("y.vel", during[1:]) == pytest.approx([-0.05] * (len(during) - 1))
        assert len(after) >= 4 and set(flat("y.vel", after[2:])) == {0.0}
    finally:
        window.close()
        app.processEvents()
        bridge.close()
        executor.remove_node(bridge)
        bridge.destroy_node()
        node.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
        stop.set()
        thread.join(timeout=3.0)
