"""Goal speed updates use a simulated register bank, never a serial port."""

import pytest

from lerobot.robots.lekiwi import LeKiwi


class SpeedBus:
    def __init__(self):
        self.values = {"arm_shoulder_pan": 1000, "arm_elbow_flex": 1000}
        self.dropped = 0
        self.events = []

    def sync_write(self, register, values, **kwargs):
        self.events.append(("broadcast", register))
        if self.dropped:
            self.dropped -= 1
        else:
            self.values.update(values)

    def write(self, register, motor, value, **kwargs):
        assert register == "Goal_Speed"
        self.events.append(("write", motor))
        if self.dropped:
            self.dropped -= 1
        else:
            self.values[motor] = value

    def read(self, register, motor, **kwargs):
        assert register == "Goal_Speed"
        self.events.append(("read", motor))
        return self.values[motor]


def robot_with_speed_bus():
    robot = object.__new__(LeKiwi)
    robot.bus = SpeedBus()
    robot.speed_unit = {"arm_shoulder_pan": 50, "arm_elbow_flex": 1}
    robot.full_goal_speed = {"arm_shoulder_pan": 455, "arm_elbow_flex": 22756}
    robot.goal_speed = None
    return robot


def test_dropped_speed_cap_is_retried_and_verified_before_caching():
    robot = robot_with_speed_bus()
    robot.bus.dropped = 1
    robot._set_goal_speed(50)
    assert robot.bus.values == {"arm_shoulder_pan": 11, "arm_elbow_flex": 569}
    assert robot.goal_speed == 50
    # A stable cap adds no reads or writes in the control loop.
    count = len(robot.bus.events)
    for _ in range(100):
        robot._set_goal_speed(50)
    assert len(robot.bus.events) == count


def test_failed_speed_update_is_not_cached_and_a_later_action_can_retry():
    robot = robot_with_speed_bus()
    robot.bus.dropped = 100
    with pytest.raises((RuntimeError, ConnectionError), match="Goal_Speed"):
        robot._set_goal_speed(50)
    assert robot.goal_speed is None
    assert len(robot.bus.events) < 30  # Retry is bounded.
    robot.bus.dropped = 0
    robot._set_goal_speed(50)
    assert robot.bus.values == {"arm_shoulder_pan": 11, "arm_elbow_flex": 569}


def test_lifting_cap_is_also_verified_and_never_changes_gripper_speed():
    robot = robot_with_speed_bus()
    robot._set_goal_speed(50)
    robot.bus.dropped = 1
    robot._set_goal_speed(0)
    assert robot.bus.values == {"arm_shoulder_pan": 455, "arm_elbow_flex": 22756}


def test_partial_failed_cap_invalidates_old_cache_before_retrying_old_cap():
    robot = robot_with_speed_bus()
    robot._set_goal_speed(50)
    write = robot.bus.write

    def fail_second_motor(register, motor, value, **kwargs):
        if motor == "arm_elbow_flex":
            raise ConnectionError("Goal_Speed communication failure")
        write(register, motor, value, **kwargs)

    robot.bus.write = fail_second_motor
    with pytest.raises(ConnectionError, match="Goal_Speed"):
        robot._set_goal_speed(100)
    assert robot.bus.values == {"arm_shoulder_pan": 23, "arm_elbow_flex": 569}
    robot.bus.write = write
    robot._set_goal_speed(50)
    assert robot.bus.values == {"arm_shoulder_pan": 11, "arm_elbow_flex": 569}
