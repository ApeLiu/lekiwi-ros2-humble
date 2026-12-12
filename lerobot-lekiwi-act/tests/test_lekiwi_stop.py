"""Stop acknowledgement and startup ordering use only simulated registers."""

from types import SimpleNamespace

import pytest

from lerobot.robots.lekiwi import LeKiwi


WHEELS = ["base_left_wheel", "base_back_wheel", "base_right_wheel"]


class StopBus:
    def __init__(self):
        self.values = dict.fromkeys(WHEELS, 1234)
        self.drops = dict.fromkeys(WHEELS, 0)
        self.faults = {}
        self.events = []
        self.is_connected = True

    def write(self, register, motor, value, **kwargs):
        assert register == "Goal_Velocity" and kwargs.get("normalize") is False
        self.events.append(("write", motor, value))
        if motor in self.faults:
            raise self.faults[motor]
        if self.drops[motor]:
            self.drops[motor] -= 1
        else:
            self.values[motor] = value

    def read(self, register, motor, **kwargs):
        assert register == "Goal_Velocity" and kwargs.get("normalize") is False
        self.events.append(("read", motor))
        return self.values[motor]

    def sync_write(self, register, values, **kwargs):
        self.events.append(("broadcast", register, values.copy()))
        self.values.update(values)


def robot_with_stop_bus():
    robot = object.__new__(LeKiwi)
    robot.id = "synthetic"
    robot.bus = StopBus()
    robot.base_motors = WHEELS.copy()
    robot.arm_motors = []
    robot.gripper = None
    robot.cameras = {}
    return robot


def test_stop_retries_dropped_zero_until_each_wheel_readback_is_zero():
    robot = robot_with_stop_bus()
    robot.bus.drops[WHEELS[0]] = 1
    robot.stop_base()
    assert robot.bus.values == dict.fromkeys(WHEELS, 0)
    assert len([event for event in robot.bus.events if event[:2] == ("write", WHEELS[0])]) == 2
    assert not any(event[0] == "broadcast" for event in robot.bus.events)


def test_stop_faults_are_bounded_and_do_not_skip_other_wheels():
    robot = robot_with_stop_bus()
    robot.bus.faults = {WHEELS[0]: ConnectionError("offline"), WHEELS[1]: RuntimeError("bad ack")}
    with pytest.raises(RuntimeError, match="base_left_wheel.*base_back_wheel"):
        robot.stop_base()
    assert robot.bus.values[WHEELS[2]] == 0
    assert len(robot.bus.events) <= 20
    robot.bus.faults.clear()
    robot.stop_base()
    assert robot.bus.values == dict.fromkeys(WHEELS, 0)


def test_stop_readback_failure_is_reported_and_can_be_retried():
    robot = robot_with_stop_bus()
    robot.bus.drops = dict.fromkeys(WHEELS, 100)
    with pytest.raises(RuntimeError, match="Goal_Velocity"):
        robot.stop_base()
    assert len(robot.bus.events) <= 20
    robot.bus.drops = dict.fromkeys(WHEELS, 0)
    robot.stop_base()


def test_zero_actions_verify_stop_once_until_a_nonzero_action_invalidates_it():
    robot = robot_with_stop_bus()
    robot.send_action({"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0})
    assert robot.bus.values == dict.fromkeys(WHEELS, 0)
    count = len(robot.bus.events)
    for _ in range(100):
        robot.send_action({"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0})
    assert len(robot.bus.events) == count
    robot.send_action({"x.vel": 0.1, "y.vel": 0.0, "theta.vel": 0.0})
    count = len(robot.bus.events)
    robot.send_action({"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0})
    assert any(event[0] == "read" for event in robot.bus.events[count:])
    assert robot.bus.values == dict.fromkeys(WHEELS, 0)


def test_failed_zero_action_cannot_cache_unverified_stop():
    robot = robot_with_stop_bus()
    robot.bus.drops = dict.fromkeys(WHEELS, 100)
    with pytest.raises(RuntimeError):
        robot.send_action({"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0})
    robot.bus.drops = dict.fromkeys(WHEELS, 0)
    robot.send_action({"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0})
    assert robot.bus.values == dict.fromkeys(WHEELS, 0)


def test_nonzero_action_cannot_bypass_a_previous_unconfirmed_stop():
    robot = robot_with_stop_bus()
    robot.bus.drops = dict.fromkeys(WHEELS, 100)
    with pytest.raises(RuntimeError):
        robot.stop_base()
    robot.bus.events.clear()
    with pytest.raises(RuntimeError):
        robot.send_action({"x.vel": 0.1, "y.vel": 0.0, "theta.vel": 0.0})
    assert not any(event[0] == "broadcast" for event in robot.bus.events)
    robot.bus.drops = dict.fromkeys(WHEELS, 0)
    robot.send_action({"x.vel": 0.1, "y.vel": 0.0, "theta.vel": 0.0})
    assert robot.bus.events[-1][0] == "broadcast"


class ConfigureBus(StopBus):
    def write(self, register, motor, value, **kwargs):
        if register == "Goal_Position":
            self.values[motor] = value
            self.events.append(("write_position", motor, value))
        elif register == "Goal_Velocity":
            super().write(register, motor, value, **kwargs)

    def read(self, register, motor, **kwargs):
        if register == "Phase":
            return 4
        return self.values[motor] if register == "Goal_Position" else super().read(register, motor, **kwargs)

    def disable_torque(self):
        self.events.append(("disable",))

    def sync_read(self, register, motors, **kwargs):
        return {motor: 2048 for motor in motors}

    def configure_motors(self):
        pass

    def set_operating_mode(self, mode, motors):
        self.events.append(("mode", mode))

    def enable_torque(self):
        self.events.append(("enable", self.values.copy()))


def test_configure_verifies_zero_before_enabling_wheels():
    robot = robot_with_stop_bus()
    robot.bus = ConfigureBus()
    robot.arm_motors = ["arm_wrist_roll"]
    robot.calibration = {}
    robot.config = SimpleNamespace(gripper=None)
    robot.configure()
    assert robot.bus.events[-1] == ("enable", {**dict.fromkeys(WHEELS, 0), "arm_wrist_roll": 2048})
    assert any(event[0] == "read" for event in robot.bus.events)


def test_configure_failed_stop_never_enables_torque():
    robot = robot_with_stop_bus()
    robot.bus = ConfigureBus()
    robot.bus.drops = dict.fromkeys(WHEELS, 100)
    robot.arm_motors = ["arm_wrist_roll"]
    robot.calibration = {}
    robot.config = SimpleNamespace(gripper=None)
    with pytest.raises(RuntimeError, match="Goal_Velocity"):
        robot.configure()
    assert not any(event[0] == "enable" for event in robot.bus.events)


def test_bus_open_is_followed_by_stop_before_camera_warmup():
    robot = robot_with_stop_bus()
    robot.calibration = {}
    robot.bus.calibration = {}
    robot.bus.read_calibration = lambda: {"uncalibrated": None}
    robot.bus.connect = lambda **kwargs: robot.bus.events.append(("connect", kwargs))
    robot.bus._handshake = lambda: robot.bus.events.append(("handshake",))
    robot.configure = lambda: robot.bus.events.append(("configure",))
    robot.cameras = {"front": SimpleNamespace(is_connected=False, connect=lambda: robot.bus.events.append(("camera",)))}
    robot.connect(calibrate=False)
    events = robot.bus.events
    assert events[0] == ("connect", {"handshake": False})
    assert events[-2:] == [("camera",), ("configure",)]
    assert events[-3] == ("handshake",)
    assert all(event[0] in ("write", "read") for event in events[1:-3])
