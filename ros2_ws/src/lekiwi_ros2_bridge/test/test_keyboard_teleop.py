"""Keyboard teleop script: key mapping, stepping, and the real bridge driven from the Qt window."""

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
from lekiwi_ros2_bridge.core import POSITION_KEYS

SCRIPT = Path(__file__).resolve().parents[3] / "scripts" / "keyboard_teleop.py"
spec = importlib.util.spec_from_file_location("lekiwi_keyboard_teleop", SCRIPT)
kt = importlib.util.module_from_spec(spec)
spec.loader.exec_module(kt)


class Recorder:
    def __init__(self, owner, name):
        self.owner, self.name = owner, name

    def publish(self, message):
        getattr(self.owner, self.name).append(message)


class FakeNode:
    """The attributes and calls that apply_held_keys and move_arm use; move_arm is the real one."""

    def __init__(self, ready=True, invert=()):
        self.base_speed, self.turn_speed, self.invert = 0.05, 0.2, frozenset(invert)
        self.base_moving, self.ready = False, ready
        self.limits = {name: math.radians(60) for name in kt.JOINTS}
        self.positions, self.gripper_position = {}, None
        self.gripper_at, self.last_step = float("-inf"), float("-inf")
        self.velocities, self.arm_goals, self.gripper_goals = [], [], []
        self.arm, self.gripper = Recorder(self, "arm_goals"), Recorder(self, "gripper_goals")

    def controls_ready(self):
        return self.ready

    def send_velocity(self, x=0.0, y=0.0, turn=0.0):
        self.velocities.append((x, y, turn))

    def move_arm(self, directions):
        kt.KeyboardTeleop.move_arm(self, directions)


def names_and_positions(goal):
    return list(goal.name), [round(math.degrees(p), 6) for p in goal.position]


def gripper_values(node):
    return [message.data for message in node.gripper_goals]


def test_held_key_drives_until_released_and_the_key_set_matches_the_sim():
    node = FakeNode()
    kt.apply_held_keys(node, {"w"})
    kt.apply_held_keys(node, {"w"})
    kt.apply_held_keys(node, set())
    assert node.velocities == [(0.05, 0.0, 0.0), (0.05, 0.0, 0.0), (0.0, 0.0, 0.0)]
    assert node.arm_goals == [] and not node.base_moving
    # Base keys from local_teleop.py; arm keys from lekiwi_teleoperate ArmTeleop.ARM_TELEOP_KEYS.
    assert kt.MOTION_KEYS == set("wasdzxtgyhujikolp;")
    assert kt.ARM_KEYS == {
        "shoulder_pan": ("t", "g"),
        "shoulder_lift": ("y", "h"),
        "elbow_flex": ("u", "j"),
        "wrist_flex": ("i", "k"),
        "wrist_roll": ("o", "l"),
        "gripper": ("p", ";"),
    }


def test_base_directions_and_diagonal_speed_limit():
    node = FakeNode()
    kt.apply_held_keys(node, {"w", "a", "z"})
    x, y, turn = node.velocities[-1]
    assert x > 0 and y > 0 and turn == 0.2 and math.hypot(x, y) == pytest.approx(0.05)
    kt.apply_held_keys(node, {"s", "d", "x"})
    assert node.velocities[-1][0] < 0 and node.velocities[-1][1] < 0 and node.velocities[-1][2] == -0.2


def test_arm_pairs_follow_the_sim_and_invert_flips_a_joint():
    # In the sim every first key increases its joint (T pan right, G pan left, ...).
    for name, (positive, negative) in kt.ARM_KEYS.items():
        node = FakeNode()
        with patch.object(kt, "monotonic", side_effect=[1.0, 1.2]):
            if name == "gripper":
                node.gripper_position, node.gripper_at = 50.0, 1.0
            else:
                node.positions = {name: 0.0}
            kt.apply_held_keys(node, {positive})
            kt.apply_held_keys(node, {negative})
        if name == "gripper":
            # The fake has no feedback, so both steps start from the same measured gripper position.
            assert gripper_values(node) == [54.0, 46.0], name
        else:
            assert [names_and_positions(g) for g in node.arm_goals] == [([name], [3.0]), ([name], [-3.0])], name
            assert node.velocities == []
    node = FakeNode(invert={"shoulder_pan"})
    node.positions = {"shoulder_pan": 0.0}
    with patch.object(kt, "monotonic", return_value=1.0):
        kt.apply_held_keys(node, {"t"})
    assert names_and_positions(node.arm_goals[-1]) == (["shoulder_pan"], [-3.0])


def test_opposite_keys_cancel_and_lost_feedback_stops_the_base():
    node = FakeNode()
    kt.apply_held_keys(node, {"w", "s", "i", "k"})
    assert node.velocities == [] and node.arm_goals == []
    node = FakeNode()
    kt.apply_held_keys(node, {"w"})
    node.ready = False
    kt.apply_held_keys(node, {"w"})
    assert node.velocities == [(0.05, 0.0, 0.0), (0.0, 0.0, 0.0)] and not node.base_moving


def test_held_joint_steps_from_the_measured_position_and_stops_at_the_limit():
    node = FakeNode()
    ticks = iter([1.0, 1.2, 1.4, 1.6, 1.8, 2.0])
    with patch.object(kt, "monotonic", side_effect=lambda: next(ticks)):
        node.positions = {"elbow_flex": 0.0}
        kt.apply_held_keys(node, {"u"})
        assert names_and_positions(node.arm_goals[-1]) == (["elbow_flex"], [3.0])
        node.positions = {"elbow_flex": math.radians(59.0)}
        kt.apply_held_keys(node, {"u"})
        assert names_and_positions(node.arm_goals[-1]) == (["elbow_flex"], [60.0])
        # A joint up to 2 degrees past its limit may only move back; further out it is left alone.
        before = len(node.arm_goals)
        node.positions = {"elbow_flex": math.radians(61.0)}
        kt.apply_held_keys(node, {"u"})
        kt.apply_held_keys(node, {"j"})
        assert len(node.arm_goals) == before + 1
        assert names_and_positions(node.arm_goals[-1]) == (["elbow_flex"], [58.0])
        node.positions = {"elbow_flex": math.radians(70.0)}
        kt.apply_held_keys(node, {"j"})
        # No measured position: nothing is commanded for that joint.
        node.positions = {}
        kt.apply_held_keys(node, {"u"})
        assert len(node.arm_goals) == before + 1


def test_steps_are_rate_limited_and_the_gripper_needs_fresh_feedback():
    node = FakeNode()
    node.positions = {"elbow_flex": 0.0}
    with patch.object(kt, "monotonic", side_effect=[1.0, 1.05]):
        kt.apply_held_keys(node, {"u"})
        kt.apply_held_keys(node, {"u"})
    assert len(node.arm_goals) == 1
    node = FakeNode()
    node.gripper_position, node.gripper_at = 50.0, 0.9
    with patch.object(kt, "monotonic", side_effect=[1.0, 1.2]):
        kt.apply_held_keys(node, {"p"})
        node.gripper_at = float("-inf")
        kt.apply_held_keys(node, {"p"})
    assert gripper_values(node) == [54.0]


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
        jpeg = cv2.imencode(".jpg", np.zeros((16, 16, 3), dtype=np.uint8))[1].tobytes()
        ready.set()
        try:
            while not stop.is_set():
                while command.poll(0):
                    action = command.recv_json()
                    received.put(action)
                    state.update(action)
                try:
                    header = json.dumps(state | {"_cams": ["front", "wrist"]}).encode()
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

        during, after = held("w", 0.3)
        assert len(during) >= 5 and flat("x.vel", during[1:]) == pytest.approx([0.05] * (len(during) - 1)), "W repeats"
        # The bridge may send one more tick with the speed that was already in flight when W was released.
        assert after and flat("x.vel", after[1:]) == pytest.approx([0.0] * (len(after) - 1)), "Releasing W stops"
        assert all(set(a) == {"x.vel", "y.vel", "theta.vel"} for a in during[1:] + after), "No arm goal from a base key"

        during, after = held("u", 0.55)
        elbow = flat("arm_elbow_flex.pos", during + after)
        assert elbow and elbow[-1] == max(elbow), "The elbow goal holds after release"
        steps = sorted({round(value, 6) for value in elbow})
        assert steps == [3.0 * (i + 1) for i in range(len(steps))] and 3 <= len(steps) <= 6
        assert all(set(a) <= {"arm_elbow_flex.pos", "x.vel", "y.vel", "theta.vel"} for a in during), "Only the elbow"

        during, after = held("o", 0.9)
        roll = flat("arm_wrist_roll.pos", during + after)
        assert roll and max(roll) == pytest.approx(6.0), "A held joint stops at its limit"
        assert flat("arm_elbow_flex.pos", after) == pytest.approx([max(elbow)] * len(after)), "The elbow still holds"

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
        assert after and flat("y.vel", after[1:]) == pytest.approx([0.0] * (len(after) - 1))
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
