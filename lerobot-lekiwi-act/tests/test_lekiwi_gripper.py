import contextlib
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig
from lerobot.robots.lekiwi.gripper import GripperConfig


GRIPPER = "arm_gripper"
GRIPPER_KEY = GRIPPER + ".pos"
ZERO_BASE = {"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0}


class SimulatedBus:
    is_connected = True

    def __init__(self):
        self.position = 70.0
        self.torque_limit = 900
        self.factory_limit = 900
        self.current = self.load = 0
        self.lost_current = self.ignore_torque_write = False
        self.events = []
        self.goal_speeds = {}
        self.goal_velocities = {}
        self.goal_positions = {}

    def disable_torque(self, motors=None, **kwargs):
        self.events.append(("disable_torque",))

    def enable_torque(self):
        self.events.append(("enable_torque",))

    def configure_motors(self):
        pass

    def set_operating_mode(self, *args):
        pass

    def read(self, register, motor, **kwargs):
        if register == "Goal_Position":
            return self.goal_positions[motor]
        if register == "Goal_Speed":
            return self.goal_speeds[motor]
        if register == "Goal_Velocity":
            return self.goal_velocities[motor]
        if register in ("Present_Current", "Present_Load", "Torque_Limit"):
            assert motor == GRIPPER
        if register == "Present_Current" and self.lost_current:
            raise ConnectionError("simulated timeout")
        return {
            "Torque_Limit": self.torque_limit, "Present_Current": self.current,
            "Present_Load": self.load, "Present_Position": self.position, "Phase": 4,
        }[register]

    def write(self, register, motor, value, **kwargs):
        self.events.append((register, motor, value))
        if register == "Goal_Position":
            self.goal_positions[motor] = value
        if register == "Goal_Speed":
            self.goal_speeds[motor] = value
        if register == "Goal_Velocity":
            self.goal_velocities[motor] = value
        if register == "Torque_Limit" and not self.ignore_torque_write:
            self.torque_limit = value

    def sync_read(self, register, motors, *, normalize=True, **kwargs):
        values = {"Present_Position": 0.0 if normalize else 2048,
                  "Present_Velocity": 0, "Max_Torque_Limit": self.factory_limit}
        result = dict.fromkeys(motors, values[register])
        if register == "Present_Position" and normalize:
            result[GRIPPER] = self.position
        return result

    def sync_write(self, register, values, *, normalize=True):
        self.events.append((register, dict(values), normalize))


class GripperTests(unittest.TestCase):
    def setUp(self):
        self.clock = 100.0
        self.clock_patch = patch("lerobot.robots.lekiwi.gripper.monotonic", side_effect=lambda: self.clock)
        self.clock_patch.start()
        self.addCleanup(self.clock_patch.stop)
        directory = self.enterContext(TemporaryDirectory())
        calibration = {
            motor: {"id": index, "drive_mode": 0, "homing_offset": 0, "range_min": 100, "range_max": 4000}
            for index, motor in enumerate(
                ("arm_shoulder_pan", "arm_shoulder_lift", "arm_elbow_flex", "arm_wrist_flex", "arm_wrist_roll",
                 GRIPPER, "base_left_wheel", "base_back_wheel", "base_right_wheel"), start=1
            )
        }
        (Path(directory) / "synthetic.json").write_text(json.dumps(calibration))
        self.robot = LeKiwi(LeKiwiConfig(
            id="synthetic", calibration_dir=Path(directory), cameras={}, max_relative_target=180.0,
            gripper=GripperConfig(),
        ))
        self.bus = SimulatedBus()
        # Use the original definition lookup for the existing wrist range check.
        self.bus.resolution = self.robot.bus.resolution
        self.bus.motors = self.robot.bus.motors
        self.robot.bus = self.bus

    def configure(self):
        with contextlib.redirect_stdout(io.StringIO()):
            self.robot.configure()

    def command(self, target):
        return self.robot.send_action(ZERO_BASE | {GRIPPER_KEY: target, "arm_elbow_flex.pos": 12.0})

    def observe(self, position, current=0, load=0):
        self.clock += 0.11
        self.bus.position, self.bus.current, self.bus.load = position, current, load
        return self.robot.get_observation()

    def test_only_id_6_gets_runtime_limit_before_torque_and_readback_is_required(self):
        self.bus.factory_limit = 180
        self.configure()
        limit = ("Torque_Limit", GRIPPER, 180)
        self.assertEqual([e for e in self.bus.events if e[0] == "Torque_Limit"], [limit])
        self.assertLess(self.bus.events.index(limit), self.bus.events.index(("enable_torque",)))
        self.bus.events.clear()
        self.bus.factory_limit = 900
        self.bus.ignore_torque_write = True
        with self.assertRaisesRegex(RuntimeError, "Torque_Limit"):
            self.configure()
        self.assertNotIn(("enable_torque",), self.bus.events)

    def test_closing_contact_holds_then_opens_and_other_goals_pass_through(self):
        self.configure()
        self.assertEqual(self.command(0)[GRIPPER_KEY], 0)
        with self.assertLogs("lerobot.robots.lekiwi.gripper", level="INFO") as log:
            self.observe(62, 60)
            self.observe(54, 60)
            self.observe(45, 60)
            self.assertEqual(self.bus.torque_limit, 200)
            self.observe(44.8, 0x8000 | 60, -160)
            self.observe(44.7, 0x8000 | 60, -160)
        self.assertTrue(any("contact" in line and "390" in line for line in log.output))
        self.assertEqual(self.bus.torque_limit, 100)
        self.assertAlmostEqual(self.command(0)[GRIPPER_KEY], 43.5)
        self.assertEqual(self.command(0)["arm_elbow_flex.pos"], 12.0)
        self.assertIn(("Goal_Position", {GRIPPER: 43.5, "arm_elbow_flex": 12.0}, True), self.bus.events)
        self.assertFalse(any(e[0] == "Max_Torque_Limit" for e in self.bus.events))
        self.assertEqual(self.command(80)[GRIPPER_KEY], 80)
        self.observe(50)
        self.assertEqual(self.bus.torque_limit, 200)

    def test_opening_and_reaching_empty_goal_do_not_trigger_contact(self):
        self.configure()
        self.command(100)
        for _ in range(4):
            self.observe(72, 60, 300)
        self.assertEqual(self.bus.torque_limit, 200)
        self.command(0)
        for _ in range(4):
            self.observe(0.4, 50, 200)
        self.assertEqual(self.bus.torque_limit, 200)
        self.assertEqual(self.command(80)[GRIPPER_KEY], 80)

    def test_feedback_timeout_stops_closing_but_preserves_opening_and_other_joints(self):
        self.configure()
        self.command(0)
        self.bus.lost_current = True
        with self.assertLogs("lerobot.robots.lekiwi.gripper", level="WARNING"):
            obs = self.observe(43)
        self.assertEqual(obs[GRIPPER_KEY], 43)
        self.assertIn(("Goal_Position", GRIPPER, 43), self.bus.events)
        held = self.command(0)
        self.assertEqual(held[GRIPPER_KEY], 43)
        self.assertEqual(held["arm_elbow_flex.pos"], 12.0)
        self.assertEqual(self.command(80)[GRIPPER_KEY], 80)
        self.bus.lost_current = False
        self.observe(60)
        self.assertEqual(self.command(0)[GRIPPER_KEY], 0)

    def test_load_alone_can_detect_contact_and_full_open_releases_at_top_of_range(self):
        self.bus.position = 99.0
        self.configure()
        self.command(0)
        self.observe(99, load=180)
        for _ in range(3):
            self.observe(99)
        self.assertEqual(self.bus.torque_limit, 200)
        for _ in range(3):
            self.observe(99, load=180)
        self.assertEqual(self.bus.torque_limit, 100)
        self.assertEqual(self.command(100)[GRIPPER_KEY], 100)

    def test_failed_hold_limit_stops_squeezing_until_readback_succeeds(self):
        self.configure()
        self.command(0)
        self.observe(49, 60)
        self.observe(49, 60)
        self.bus.ignore_torque_write = True
        with self.assertLogs("lerobot.robots.lekiwi.gripper", level="WARNING"):
            self.observe(49, 60)
        self.assertEqual(self.command(0)[GRIPPER_KEY], 49)
        self.bus.ignore_torque_write = False
        self.observe(49, 60)
        self.assertEqual(self.bus.torque_limit, 100)
        self.assertAlmostEqual(self.command(0)[GRIPPER_KEY], 47.8)

    def test_stale_opening_blocks_new_gripper_targets_only(self):
        self.configure()
        self.clock += 0.5
        applied = self.command(0)
        self.assertNotIn(GRIPPER_KEY, applied)
        self.assertEqual(applied["arm_elbow_flex.pos"], 12.0)

    def test_legacy_config_does_not_write_runtime_gripper_limit(self):
        self.robot.config.gripper = None
        self.configure()
        self.assertFalse(any(e[0] == "Torque_Limit" for e in self.bus.events))
        self.assertEqual(self.command(0)[GRIPPER_KEY], 0)

    def test_reconfigure_invalidates_speed_cache_after_motor_restart(self):
        self.configure()
        self.command(0)
        # A restarted servo no longer retains the previously verified cap.
        self.bus.goal_speeds = dict.fromkeys(self.bus.goal_speeds, 1)
        self.configure()
        self.command(0)
        self.assertEqual(self.bus.goal_speeds, self.robot.full_goal_speed)

    def test_disconnect_releases_torque_and_cameras_even_if_base_stop_fails(self):
        events = []
        self.robot.cameras = {
            "front": SimpleNamespace(is_connected=True, disconnect=lambda: events.append("camera"))
        }
        self.bus.disconnect = lambda disable_torque: events.append(("bus", disable_torque))
        self.bus.disable_torque = lambda motors, **kw: events.append(("base_torque_off", motors))
        self.robot.config.disable_torque_on_disconnect = False
        with patch.object(self.robot, "stop_base", side_effect=ConnectionError("base unavailable")):
            with self.assertRaisesRegex(ConnectionError, "base unavailable"):
                self.robot.disconnect()
        self.assertEqual(events, [("base_torque_off", self.robot.base_motors), ("bus", False), "camera"])


if __name__ == "__main__":
    unittest.main()
