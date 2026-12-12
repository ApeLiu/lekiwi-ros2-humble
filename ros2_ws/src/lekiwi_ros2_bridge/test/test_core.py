import math
import pytest

from lekiwi_ros2_bridge.core import Controller, JOINTS, POSITION_KEYS, VELOCITY_KEYS, MAX_GOAL_SPEED, FOLLOW_ARM_SPEED, parse_header


def observation():
    return {
        **dict(zip(POSITION_KEYS, [10.0, 20.0, 30.0, 40.0, 50.0, 60.0])),
        "x.vel": 0.0,
        "y.vel": 0.0,
        "theta.vel": 0.0,
    }


def ready():
    c = Controller(command_timeout=0.3, observation_timeout=0.5)
    c.observe(observation(), 10.0)
    return c


def test_no_action_before_observation_or_user_command():
    c = Controller()
    assert c.action(10.0) == {"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0}
    c.observe(observation(), 10.0)
    assert c.action(10.0) == {"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0}


def test_twist_units_limits_and_fresh_observation_required():
    c = ready()
    c.twist(0.1, -0.1, math.pi / 2, 10.0)
    action = c.action(10.1)
    assert action["theta.vel"] == pytest.approx(90.0)
    assert action["x.vel"] == 0.1
    assert set(action) == set(VELOCITY_KEYS)
    assert c.action(10.4)["x.vel"] == 0.0
    assert c.action(10.6) == {"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0}
    with pytest.raises(ValueError):
        c.twist(float("nan"), 0.0, 0.0, 11.0)


def test_keyboard_stop_and_estop_do_not_start_arm_control():
    c = ready()
    c.twist(0.0, 0.0, 0.0, 10.1)
    assert set(c.action(10.1)) == set(VELOCITY_KEYS)
    c.estop(True, 10.2)
    assert set(c.action(10.2)) == set(VELOCITY_KEYS)


def test_estop_without_fresh_observation_always_sends_only_base_stop():
    c = Controller()
    c.estop(True, 10.0)
    assert c.stopped
    assert c.action(10.0) == dict.fromkeys(VELOCITY_KEYS, 0.0)
    c.estop(False, 10.1)
    assert c.action(10.1) == {"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0}


def test_estop_stale_state_never_replays_old_arm_goals_and_rebuilds_hold_on_reconnect():
    c = ready()
    c.arm([JOINTS[0]], [1.5], 10.0)
    c.estop(True, 11.0)
    assert c.action(11.0) == dict.fromkeys(VELOCITY_KEYS, 0.0)
    fresh = observation() | {POSITION_KEYS[0]: 42.0}
    c.observe(fresh, 11.1)
    assert c.stopped
    assert c.action(11.1) == {POSITION_KEYS[0]: 42.0} | dict.fromkeys(VELOCITY_KEYS, 0.0)
    assert c.action(12.0) == dict.fromkeys(VELOCITY_KEYS, 0.0)
    c.observe(fresh | {POSITION_KEYS[0]: 43.0}, 12.1)
    assert c.action(12.1)[POSITION_KEYS[0]] == 43.0
    with pytest.raises(ValueError, match="latched"):
        c.arm([JOINTS[0]], [0.0], 12.1)
    c.estop(False, 12.2)
    assert c.action(12.2) == {"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0}


def test_ordinary_reconnect_does_not_restore_arm_or_base_commands():
    c = ready()
    c.arm([JOINTS[0]], [1.5], 10.0)
    c.twist(0.1, 0.0, 0.0, 10.0)
    c.observe(observation(), 11.0)
    assert not c.armed and not c.goals
    assert c.action(11.0) == {"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0}


def test_estop_holds_fixed_fresh_pose_until_a_real_reconnect():
    c = ready()
    c.arm([JOINTS[1]], [1.5], 10.0)
    c.estop(True, 10.1)
    assert c.action(10.1)[POSITION_KEYS[1]] == 20.0
    c.observe(observation() | {POSITION_KEYS[1]: 21.0}, 10.2)
    assert c.action(10.2)[POSITION_KEYS[1]] == 20.0
    assert c.action(10.8) == dict.fromkeys(VELOCITY_KEYS, 0.0)
    c.observe(observation() | {POSITION_KEYS[1]: 22.0}, 10.9)
    assert c.action(10.9)[POSITION_KEYS[1]] == 22.0


def test_joint_names_radians_and_independent_gripper():
    c = ready()
    c.arm([JOINTS[0]], [math.pi / 2], 10.0)
    assert c.action(10.1)[POSITION_KEYS[0]] == pytest.approx(90.0)
    c.gripper(25.0, 10.0)
    assert c.action(10.1)["arm_gripper.pos"] == 25.0
    for names, values in [(["unknown"], [0.0]), ([JOINTS[0]] * 2, [0.0, 0.0]), ([JOINTS[0]], [])]:
        with pytest.raises(ValueError):
            c.arm(names, values, 10.0)
    with pytest.raises(ValueError):
        c.gripper(101.0, 10.0)


def test_arm_goal_speed_is_forwarded_for_ros_and_reset_elsewhere():
    c = ready()
    c.arm([JOINTS[0]], [0.0], 10.0)
    assert "arm_goal_speed" not in c.action(10.0), "No cap unless one is asked for"
    c.arm([JOINTS[0]], [0.0], 10.05, speed=30.0)
    assert c.action(10.05)["arm_goal_speed"] == 30.0
    c.twist(0.1, 0.0, 0.0, 10.05)  # a base command leaves the arm's cap alone
    assert c.action(10.05)["arm_goal_speed"] == 30.0 and c.action(10.05)["x.vel"] == 0.1
    c.arm([JOINTS[0]], [0.0], 10.1)
    assert "arm_goal_speed" not in c.action(10.1), "An arm command without a speed lifts the cap"
    for bad in (-1.0, float("nan"), float("inf"), MAX_GOAL_SPEED + 1):
        with pytest.raises(ValueError):
            c.arm([JOINTS[0]], [0.0], 10.1, speed=bad)
    c.arm([JOINTS[0]], [0.0], 10.1, speed=MAX_GOAL_SPEED)
    c.select("record", 10.15)
    assert c.external("record", observation(), 10.15)
    assert "arm_goal_speed" not in c.action(10.15), "Recording and policy actions carry no cap"
    c.select("ros", 10.2)
    c.arm([JOINTS[0]], [0.0], 10.2, speed=30.0)
    c.estop(True, 10.25)
    held = c.action(10.25)
    assert "arm_goal_speed" not in held and held[POSITION_KEYS[0]] == 10.0, "Holding still needs no speed"
    c.estop(False, 10.3)
    c.arm([JOINTS[0]], [0.0], 10.3, speed=30.0)
    assert c.action(10.3)["arm_goal_speed"] == 30.0
    c.observe(observation(), 10.8)  # the observation had timed out: everything restarts
    assert c.action(10.8) == {"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0}
    c.arm([JOINTS[0]], [0.0], 10.8)
    assert "arm_goal_speed" not in c.action(10.8)


def test_source_switch_flushes_stale_commands_and_estop_latches():
    c = ready()
    c.twist(0.1, 0.0, 0.0, 10.0)
    c.select("record", 10.1)
    assert c.action(10.1)["x.vel"] == 0.0
    with pytest.raises(ValueError):
        c.twist(0.2, 0.0, 0.0, 10.1)
    assert not c.external("policy", observation(), 10.1)
    assert c.external("record", observation() | {"x.vel": 0.2}, 10.1)
    assert c.action(10.2)["x.vel"] == 0.2
    c.estop(True, 10.2)
    assert c.action(10.2)["x.vel"] == 0.0
    assert not c.external("record", observation() | {"x.vel": 0.2}, 10.3)
    c.estop(False, 10.3)
    assert c.mode == "ros"
    assert c.action(10.3) == {"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0}


def test_external_command_is_atomic_and_all_fields_finite():
    c = ready()
    c.select("policy", 10.0)
    assert not c.external("policy", {"x.vel": 0.2}, 10.0)
    invalid = observation() | {"theta.vel": float("inf")}
    assert not c.external("policy", invalid, 10.0)
    assert c.external("policy", observation() | {"theta.vel": 180.0}, 10.0)
    assert c.action(10.1)["theta.vel"] == 90.0


def test_follow_relays_bounded_keyboard_velocity_and_expires_when_commands_stop():
    c = ready()
    c.select("follow", 10.0)
    assert not c.follow_expired(10.35), "Device connection can take more than the command timeout"
    with pytest.raises(ValueError):
        c.twist(0.1, 0.0, 0.0, 10.35)
    # Safety limits still apply to keyboard base velocities.
    assert c.external("follow", observation() | {"x.vel": 9.0, "theta.vel": 900.0}, 10.31)
    assert c.action(10.31)["x.vel"] == 0.3 and c.action(10.31)["theta.vel"] == 90.0
    # A follow task without keyboard input sends zeros, so the base stays still.
    assert c.external("follow", observation(), 10.32)
    assert all(c.action(10.32)[key] == 0.0 for key in VELOCITY_KEYS)
    # Keyboard base teleop rides along with the leader goals in follow mode.
    assert c.external("follow", observation() | {"x.vel": 0.2}, 10.35)
    action = c.action(10.35)
    assert "arm_goal_speed" not in action, "Follow lifts the global servo speed cap by default"
    assert action["x.vel"] == 0.2
    c.observe(observation(), 10.4)
    assert c.follow_expired(10.66)
    c.select("follow", 10.66)
    assert c.follow_expired(10.95), "Observation timeout also applies while connecting"


def test_follow_arm_speed_is_configurable_and_defaults_to_no_cap():
    assert FOLLOW_ARM_SPEED == 0.0, "Follow must not globally cap the arm servos by default"
    c = Controller(follow_arm_speed=120.0)
    c.observe(observation(), 10.0)
    c.select("follow", 10.0)
    assert c.external("follow", observation(), 10.1)
    assert c.action(10.1)["arm_goal_speed"] == 120.0
    for bad in (-1.0, float("nan"), float("inf"), MAX_GOAL_SPEED + 1):
        with pytest.raises(ValueError):
            Controller(follow_arm_speed=bad)


def test_follow_base_velocity_zeroes_when_commands_go_stale():
    c = ready()
    c.select("follow", 10.0)
    assert c.external("follow", observation() | {"x.vel": 0.2}, 10.1)
    assert c.action(10.1)["x.vel"] == 0.2
    c.observe(observation(), 10.35)  # host observations stay fresh, but no new command arrives
    assert c.action(10.45)["x.vel"] == 0.0  # command watchdog zeroes the base velocity


def test_observation_parser_rejects_bad_frames_and_nonfinite_state():
    import json

    state = observation() | {"_cams": ["front", "wrist"]}
    result, names = parse_header([json.dumps(state).encode(), b"jpeg", b"jpeg"])
    assert names == ["front", "wrist"] and result["arm_gripper.pos"] == 60.0
    for frames in [
        [],
        [b"bad"],
        [json.dumps(state).encode()],
        [json.dumps(state | {"x.vel": float("nan")}).encode(), b"a", b"b"],
    ]:
        with pytest.raises(ValueError):
            parse_header(frames)


@pytest.mark.parametrize("source", ["follow", "record", "policy"])
def test_external_homing_accepts_exact_six_positions_and_stops_base(source):
    c = ready()
    c.select(source, 10.0)
    assert c.external(source, observation() | {"x.vel": 0.2}, 10.0)
    home = dict(zip(POSITION_KEYS, [1.0, 2.0, 3.0, 4.0, 5.0, 50.0]))
    assert c.external(source, home, 10.1)
    assert c.action(10.1) == home | {"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0}


@pytest.mark.parametrize("bad", [
    {k: 0.0 for k in POSITION_KEYS[:-1]},
    dict.fromkeys(POSITION_KEYS, 0.0) | {"x.vel": 0.2},
    observation() | {"unexpected": 1.0},
    dict.fromkeys(POSITION_KEYS, 0.0) | {"arm_gripper.pos": True},
    dict.fromkeys(POSITION_KEYS, 0.0) | {"arm_gripper.pos": float("nan")},
    dict.fromkeys(POSITION_KEYS, 0.0) | {"arm_gripper.pos": 101.0},
    None,
    [],
])
def test_external_homing_rejects_malformed_or_partial_actions_atomically(bad):
    c = ready()
    c.select("policy", 10.0)
    assert c.external("policy", observation() | {"x.vel": 0.2}, 10.0)
    before = c.action(10.0).copy()
    assert not c.external("policy", bad, 10.1)
    assert c.action(10.1) == before
