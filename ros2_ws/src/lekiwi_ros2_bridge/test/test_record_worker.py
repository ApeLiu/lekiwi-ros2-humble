"""Exercise recording orchestration with hardware substitutes and the current dataset API."""

import math
from pathlib import Path
import runpy
import sys
import types
import pytest


WORKER = Path(__file__).parents[3] / "runtime/task_runner.py"


def install_stubs(monkeypatch, modules):
    for full, attrs in modules.items():
        parts = full.split(".")
        for i in range(1, len(parts)):
            name = ".".join(parts[:i])
            if name not in sys.modules:
                stub = types.ModuleType(name)
                stub.__path__ = []
                monkeypatch.setitem(sys.modules, name, stub)
        stub = types.ModuleType(full)
        stub.__dict__.update(attrs)
        monkeypatch.setitem(sys.modules, full, stub)


@pytest.mark.parametrize("interrupt", [False, True])
def test_record_saves_pending_frames_and_finalizes_on_stop(tmp_path, monkeypatch, interrupt):
    module = runpy.run_path(str(WORKER))
    handlers = {}
    monkeypatch.setattr(module["signal"], "signal", lambda sig, fn: handlers.update({sig: fn}))
    lifecycle = []
    captured = {}

    class Device:
        def __init__(self, *a, **kw):
            if a and hasattr(a[0], "remote_ip"):
                captured["client"] = a[0]
            self.is_connected = False
            self.is_calibrated = True
            self.calibration = {"calibrated": True}
            self.action_features = {}
            self.observation_features = {}
            self.name = "lekiwi_client"

        def connect(self, **kw):
            self.is_connected = True

        def disconnect(self):
            self.is_connected = False

    class Dataset:
        pending = False

        @classmethod
        def create(cls, **kwargs):
            return cls()

        def has_pending_frames(self):
            return self.pending

        def save_episode(self):
            lifecycle.append("save")
            self.pending = False

        def finalize(self):
            lifecycle.append("finalize")

    def record_loop(**kwargs):
        kwargs["dataset"].pending = True
        if interrupt:
            handlers[module["signal"].SIGINT](None, None)
            assert kwargs["events"]["exit_early"], (
                "Original record_loop only checks exit_early inside an episode"
            )

    config = lambda *a, **kw: types.SimpleNamespace(**kw)
    stubs = {
        "start_host": dict(camera_configs=lambda cfg: {"front": tuple(cfg["front_camera_size"])}),
        "lerobot.configs.video": dict(RGBEncoderConfig=config),
        "lerobot.datasets": dict(LeRobotDataset=Dataset),
        "lerobot.processor": dict(make_default_processors=lambda: (None, None, None)),
        "lerobot.robots.lekiwi": dict(LeKiwiClient=Device, LeKiwiClientConfig=config),
        "lerobot.scripts.lerobot_record": dict(record_loop=record_loop),
        "lerobot.teleoperators.keyboard": dict(KeyboardTeleop=Device, KeyboardTeleopConfig=config),
        "lerobot.teleoperators.so_leader": dict(SO101Leader=Device, SO101LeaderConfig=config),
        "lerobot.utils.constants": dict(ACTION="action", OBS_STR="observation"),
        "lerobot.utils.feature_utils": dict(hw_to_dataset_features=lambda *args: {}),
    }
    install_stubs(monkeypatch, stubs)
    cfg = dict(
        dataset_root=str(tmp_path / "data"),
        task="Move an object",
        robot_id="lekiwi",
        leader_port="fake",
        leader_id="leader",
        front_camera_size=[320, 240],
        keyboard_invert_strafe=True,
        dataset_repo_id="local/test",
        fps=30,
        episodes=1,
        episode_time_s=30.0,
        reset_time_s=0.0,
    )
    module["record"](cfg, 5565, 5566)
    assert lifecycle == ["save", "finalize"]
    assert captured["client"].cameras == {"front": (320, 240)}
    assert captured["client"].keyboard_invert_strafe


@pytest.mark.parametrize("initial_angle", [0.0, None, float("nan")])
def test_follow_catches_up_and_runs_until_interrupted(monkeypatch, capsys, initial_angle):
    module = runpy.run_path(str(WORKER))
    base = dict.fromkeys(("x.vel", "y.vel", "theta.vel"), 0.0)
    commands, closed, observation_reads = [], [], []

    class Robot:
        action_features = base | {"arm_elbow_flex.pos": float}

        def __init__(self, config):
            assert not config.cameras

        def connect(self):
            pass

        def get_observation(self):
            observation_reads.append(1)
            return {} if initial_angle is None else {"arm_elbow_flex.pos": initial_angle}

        def send_action(self, goal):
            commands.append(goal)

        def disconnect(self):
            closed.append("robot")

    class Leader:
        calibration = {"configured": True}
        is_calibrated = True
        is_connected = False

        def __init__(self, config):
            # 主臂先停在 90°，补偿 +10° 后目标为 100°；追赶 50 个周期，再跳到 7°。
            self.samples = iter([90.0] * 51 + [7.0] * 400)

        def connect(self, *, calibrate):
            assert not calibrate
            self.is_connected = True

        def get_action(self):
            try:
                return {"elbow_flex.pos": next(self.samples)}
            except StopIteration:
                raise KeyboardInterrupt from None

        def disconnect(self):
            closed.append("leader")

    class Timer:
        def __init__(self, fps, *, records_data):
            assert fps == 30 and not records_data

        def tick(self):
            pass

        def wait(self):
            pass

    install_stubs(monkeypatch, {
        "lerobot.robots.lekiwi": dict(LeKiwiClient=Robot, LeKiwiClientConfig=types.SimpleNamespace),
        "lerobot.teleoperators.so_leader": dict(SO101Leader=Leader, SO101LeaderConfig=types.SimpleNamespace),
        "lerobot.utils.cycle_timer": dict(CycleTimer=Timer),
    })
    config = dict(
        robot_id="robot", leader_port="leader", leader_id="leader", fps=30,
        follow_joint_offsets_degrees={"arm_elbow_flex.pos": 10.0},
    )
    if initial_angle is None or not math.isfinite(initial_angle):
        with pytest.raises((RuntimeError, KeyboardInterrupt)) as error:
            module["follow"](config, 5565, 5566)
        assert isinstance(error.value, RuntimeError)
        assert "initial follower joint feedback" in str(error.value)
        assert not commands
        assert closed == ["robot", "leader"]
        return
    with pytest.raises(KeyboardInterrupt):
        module["follow"](config, 5565, 5566)
    # 每周期 2°：2, 4, …, 100；追上后直发补偿目标 100，再以主臂 7° + 补偿 10° 跟随。
    catchup = [base | {"arm_elbow_flex.pos": float(2 * i)} for i in range(1, 51)]
    assert commands == catchup + [base | {"arm_elbow_flex.pos": 100.0}] + [base | {"arm_elbow_flex.pos": 17.0}] * 400
    assert closed == ["robot", "leader"]
    # 跟随阶段不再周期性等待观测包（延迟来源）：只在软启动时读一次。
    assert len(observation_reads) == 1
    log = capsys.readouterr().out
    assert log.index("Follow catch-up from") < log.index("Follow ready")


def test_follow_combines_keyboard_base_and_q_stops_immediately(monkeypatch):
    module = runpy.run_path(str(WORKER))
    base = dict.fromkeys(("x.vel", "y.vel", "theta.vel"), 0.0)
    commands, closed = [], []

    class Robot:
        action_features = base | {"arm_elbow_flex.pos": float}
        teleop_keys = {"quit": "q"}

        def __init__(self, config):
            assert config.keyboard_invert_strafe

        def connect(self):
            pass

        def get_observation(self):
            return {"arm_elbow_flex.pos": 0.0}

        def _from_keyboard_to_base_action(self, pressed):
            return base | {"x.vel": 0.1 if "w" in pressed else 0.0}

        def send_action(self, goal):
            commands.append(goal)

        def disconnect(self):
            closed.append("robot")

    class Leader:
        calibration = {"configured": True}
        is_calibrated = True
        is_connected = False

        def __init__(self, config):
            pass

        def connect(self, *, calibrate):
            self.is_connected = True

        def get_action(self):
            return {"elbow_flex.pos": 5.0}

        def disconnect(self):
            closed.append("leader")

    class Keyboard:
        def __init__(self, config):
            self.is_connected = False
            self.samples = iter(({"w": None}, {"w": None}, {"q": None}))

        def connect(self):
            self.is_connected = True

        def get_action(self):
            return next(self.samples)

        def disconnect(self):
            closed.append("keyboard")

    class Timer:
        def __init__(self, fps, *, records_data):
            pass

        def tick(self):
            pass

        def wait(self):
            pass

    install_stubs(monkeypatch, {
        "lerobot.robots.lekiwi": dict(LeKiwiClient=Robot, LeKiwiClientConfig=types.SimpleNamespace),
        "lerobot.teleoperators.keyboard": dict(KeyboardTeleop=Keyboard, KeyboardTeleopConfig=types.SimpleNamespace),
        "lerobot.teleoperators.so_leader": dict(SO101Leader=Leader, SO101LeaderConfig=types.SimpleNamespace),
        "lerobot.utils.cycle_timer": dict(CycleTimer=Timer),
    })
    with pytest.raises(KeyboardInterrupt):
        module["follow"](dict(
            robot_id="robot", leader_port="leader", leader_id="leader", fps=30,
            follow_keyboard_base=True,
            keyboard_invert_strafe=True,
        ), 5565, 5566)
    forward = base | {"x.vel": 0.1}
    assert commands == [
        forward | {"arm_elbow_flex.pos": 2.0},
        forward | {"arm_elbow_flex.pos": 4.0},
        base | {"arm_elbow_flex.pos": 4.0},
    ]
    assert closed == ["keyboard", "robot", "leader"]
