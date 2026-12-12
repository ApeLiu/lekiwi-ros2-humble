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
            self.config = a[0] if a else types.SimpleNamespace()
            if a and hasattr(a[0], "remote_ip"):
                captured["client"] = a[0]
            self.is_connected = False
            self.is_calibrated = True
            self.calibration = {"calibrated": True}
            arm_keys = ["arm_" + joint + ".pos" for joint in
                        ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")]
            self.action_features = dict.fromkeys(arm_keys + ["x.vel", "y.vel", "theta.vel"], float)
            self.observation_features = self.action_features | {"front": (4, 4, 3), "wrist": (4, 4, 3)}
            self.name = "lekiwi_client"

        def connect(self, **kw):
            self.is_connected = True

        def disconnect(self):
            self.is_connected = False

    class Dataset:
        pending = False

        @classmethod
        def create(cls, **kwargs):
            assert kwargs["features"]["action"]["shape"] == (6,)
            assert kwargs["features"]["observation.state"]["shape"] == (6,)
            assert not any(name.endswith(".vel") for name in kwargs["features"]["action"]["names"])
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
    arm_dataset_features = runpy.run_path(str(
        Path(__file__).parents[3] / "runtime/lekiwi_recording.py"
    ))["arm_dataset_features"]
    stubs = {
        "start_host": dict(camera_configs=lambda cfg: {"front": tuple(cfg["front_camera_size"])}),
        "lerobot.configs.video": dict(RGBEncoderConfig=config),
        "lerobot.datasets": dict(LeRobotDataset=Dataset),
        "lerobot.processor": dict(make_default_processors=lambda: (None, None, None)),
        "lerobot.robots.lekiwi": dict(LeKiwiClient=Device, LeKiwiClientConfig=config),
        "lekiwi_recording": dict(arm_dataset_features=arm_dataset_features, record_loop=record_loop, validate_record_rates=runpy.run_path(
            str(Path(__file__).parents[3] / "runtime/lekiwi_recording.py")
        )["validate_record_rates"]),
        "lerobot.teleoperators.keyboard": dict(KeyboardTeleop=Device, KeyboardTeleopConfig=config),
        "lerobot.teleoperators.so_leader": dict(SO101Leader=Device, SO101LeaderConfig=config),
        "lerobot.utils.constants": dict(ACTION="action", OBS_STR="observation"),
        "lerobot.utils.feature_utils": dict(hw_to_dataset_features=lambda *args: {}),
        "lerobot.utils.keyboard_input": dict(init_keyboard_listener=lambda: (
            None, dict(stop_recording=False, exit_early=False, rerecord_episode=False)
        )),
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
