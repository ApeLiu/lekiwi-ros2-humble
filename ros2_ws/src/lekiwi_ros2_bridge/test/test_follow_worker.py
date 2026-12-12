"""Direct follow sends the first valid leader target with no startup interpolation."""

from pathlib import Path
import runpy
import types

import pytest

from test_record_worker import install_stubs

WORKER = Path(__file__).parents[3] / "runtime/task_runner.py"


def run_follow(monkeypatch, cfg=None, *, stalled=False, stale=False, missing=False, initial_age=0.0, keys=False):
    module = runpy.run_path(str(WORKER))
    clock = [100.0]
    commands, reads, closed, rates = [], [], [], []
    base = dict.fromkeys(("x.vel", "y.vel", "theta.vel"), 0.0)
    state = [0.0]
    ready_at_reads = []
    real_print = print

    def capture_print(*args, **kwargs):
        if str(args[0]).startswith("Follow ready"):
            ready_at_reads.append(len(reads))
        real_print(*args, **kwargs)

    monkeypatch.setitem(module["follow"].__globals__, "print", capture_print)
    import time
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(time, "sleep", lambda duration: clock.__setitem__(0, clock[0] + duration))

    class Robot:
        action_features = base | {"arm_elbow_flex.pos": float}
        teleop_keys = {"quit": "q"}
        last_observation_at = float("-inf")
        is_connected = False

        def __init__(self, config):
            assert not config.cameras
            assert getattr(config, "polling_timeout_ms", 15) == 0

        def connect(self):
            self.is_connected = True

        def get_observation(self):
            reads.append(clock[0])
            if missing:
                return {}
            if not stale or len(reads) == 1:
                self.last_observation_at = clock[0] - (0.49 if stale else initial_age)
            return {"arm_elbow_flex.pos": state[0]}

        def send_action(self, command):
            commands.append(command)
            if not stalled:
                state[0] = command["arm_elbow_flex.pos"]

        def _from_keyboard_to_base_action(self, pressed):
            return base | {"x.vel": 0.1 if "w" in pressed else 0.0}

        def disconnect(self):
            self.is_connected = False
            closed.append("robot")

    class Leader:
        is_connected = False
        is_calibrated = True
        calibration = {"synthetic": True}

        def __init__(self, config):
            self.samples = iter([10.0] * 20 + [40.0] * 3)

        def connect(self, **kwargs):
            self.is_connected = True

        def get_action(self):
            try:
                return {"elbow_flex.pos": next(self.samples)}
            except StopIteration:
                raise KeyboardInterrupt from None

        def disconnect(self):
            closed.append("leader")

    class Timer:
        def __init__(self, fps, *, records_data, **kwargs):
            rates.append(fps)
            self.fps = fps

        def tick(self):
            clock[0] += 1 / self.fps

        def wait(self):
            pass

        def log_run_summary(self):
            pass

    class Keyboard:
        is_connected = True
        def __init__(self, config):
            self.keys = iter(("w", "w", "q"))
        def connect(self):
            pass
        def get_action(self):
            return {next(self.keys): None}
        def disconnect(self):
            closed.append("keyboard")

    install_stubs(monkeypatch, {
        "lerobot.robots.lekiwi": dict(LeKiwiClient=Robot, LeKiwiClientConfig=types.SimpleNamespace),
        "lerobot.teleoperators.so_leader": dict(SO101Leader=Leader, SO101LeaderConfig=types.SimpleNamespace),
        "lerobot.teleoperators.keyboard": dict(KeyboardTeleop=Keyboard, KeyboardTeleopConfig=types.SimpleNamespace),
        "lerobot.utils.cycle_timer": dict(CycleTimer=Timer),
    })
    config = dict(robot_id="robot", leader_port="leader", leader_id="leader", fps=30,
                  follow_keyboard_base=keys)
    config.update(cfg or {})
    with pytest.raises((KeyboardInterrupt, RuntimeError)) as result:
        module["follow"](config, 5565, 5566)
    return result.value, commands, reads, ready_at_reads, closed, rates


def test_follow_sends_full_first_target_at_60hz_without_startup_ramp(monkeypatch, capsys):
    error, commands, reads, ready, closed, rates = run_follow(monkeypatch)
    assert isinstance(error, KeyboardInterrupt)
    assert rates == [60.0]
    assert commands[0]["arm_elbow_flex.pos"] == 10.0
    assert commands[-1]["arm_elbow_flex.pos"] == 40.0
    assert ready == [1] and len(reads) == 1
    assert closed == ["robot", "leader"]
    assert "direct" in capsys.readouterr().out


def test_follow_rate_override_keeps_the_first_target_direct(monkeypatch):
    error, commands, _, _, _, rates = run_follow(monkeypatch, {"follow_hz": 120})
    assert isinstance(error, KeyboardInterrupt)
    assert rates == [120.0]
    assert commands[0]["arm_elbow_flex.pos"] == 10.0


@pytest.mark.parametrize("scenario", ["stalled", "stale"])
def test_direct_follow_does_not_wait_for_the_follower_to_reach_leader_pose(monkeypatch, scenario):
    error, commands, reads, ready, closed, _ = run_follow(monkeypatch, **{scenario: True})
    assert isinstance(error, KeyboardInterrupt)
    assert commands[0]["arm_elbow_flex.pos"] == 10.0
    assert ready == [1] and len(reads) == 1
    assert closed == ["robot", "leader"]


@pytest.mark.parametrize("scenario", [dict(missing=True), dict(initial_age=1.0)])
def test_follow_requires_valid_fresh_initial_feedback_before_sending_any_target(monkeypatch, scenario):
    error, commands, _, ready, closed, _ = run_follow(monkeypatch, **scenario)
    assert isinstance(error, RuntimeError)
    assert "initial follower joint feedback" in str(error)
    assert not ready
    assert closed == ["robot", "leader"]
    assert not commands


def test_follow_q_stops_base_during_direct_follow(monkeypatch):
    error, commands, _, _, closed, _ = run_follow(monkeypatch, keys=True)
    assert isinstance(error, KeyboardInterrupt)
    assert [c["x.vel"] for c in commands] == [0.1, 0.1, 0.0]
    assert commands[-1]["arm_elbow_flex.pos"] == commands[-2]["arm_elbow_flex.pos"]
    assert closed == ["keyboard", "robot", "leader"]


def test_direct_first_target_includes_configured_joint_offset(monkeypatch):
    error, commands, _, _, _, _ = run_follow(monkeypatch, {
        "follow_joint_offsets_degrees": {"arm_elbow_flex.pos": 7.0},
    })
    assert isinstance(error, KeyboardInterrupt)
    assert commands[0]["arm_elbow_flex.pos"] == 17.0
    assert commands[-1]["arm_elbow_flex.pos"] == 47.0
