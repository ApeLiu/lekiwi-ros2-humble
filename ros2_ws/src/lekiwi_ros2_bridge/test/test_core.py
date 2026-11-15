import math
import pytest

from lekiwi_ros2_bridge.core import Controller, JOINTS, POSITION_KEYS, parse_header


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
    assert c.action(10.0) is None
    c.observe(observation(), 10.0)
    assert c.action(10.0) is None


def test_twist_units_limits_and_fresh_observation_required():
    c = ready()
    c.twist(0.1, -0.1, math.pi / 2, 10.0)
    action = c.action(10.1)
    assert action["theta.vel"] == pytest.approx(90.0)
    assert action["x.vel"] == 0.1
    assert action["arm_gripper.pos"] == 60.0
    assert c.action(10.4)["x.vel"] == 0.0
    assert c.action(10.6) is None
    with pytest.raises(ValueError):
        c.twist(float("nan"), 0.0, 0.0, 11.0)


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
    assert c.action(10.3) is None


def test_external_command_is_atomic_and_all_fields_finite():
    c = ready()
    c.select("policy", 10.0)
    assert not c.external("policy", {"x.vel": 0.2}, 10.0)
    invalid = observation() | {"theta.vel": float("inf")}
    assert not c.external("policy", invalid, 10.0)
    assert c.external("policy", observation() | {"theta.vel": 180.0}, 10.0)
    assert c.action(10.1)["theta.vel"] == 90.0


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
