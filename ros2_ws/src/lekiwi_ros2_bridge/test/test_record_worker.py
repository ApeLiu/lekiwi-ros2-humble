"""Exercise recording orchestration with hardware substitutes and the current dataset API."""

from pathlib import Path
import runpy
import sys
import types
import pytest


@pytest.mark.parametrize("interrupt", [False, True])
def test_record_saves_pending_frames_and_finalizes_on_stop(tmp_path, monkeypatch, interrupt):
    module = runpy.run_path(str(Path(__file__).parents[3] / "runtime/task_runner.py"))
    handlers = {}
    monkeypatch.setattr(module["signal"], "signal", lambda sig, fn: handlers.update({sig: fn}))
    lifecycle = []

    class Device:
        def __init__(self, *a, **kw):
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
    for full, attrs in stubs.items():
        parts = full.split(".")
        for i in range(1, len(parts) + 1):
            name = ".".join(parts[:i])
            if name not in sys.modules:
                stub = types.ModuleType(name)
                stub.__path__ = []
                monkeypatch.setitem(sys.modules, name, stub)
        stub = types.ModuleType(full)
        stub.__dict__.update(attrs)
        monkeypatch.setitem(sys.modules, full, stub)
    cfg = dict(
        dataset_root=str(tmp_path / "data"),
        task="Move an object",
        robot_id="lekiwi",
        leader_port="fake",
        leader_id="leader",
        dataset_repo_id="local/test",
        fps=30,
        episodes=1,
        episode_time_s=30.0,
        reset_time_s=0.0,
    )
    module["record"](cfg, 5565, 5566)
    assert lifecycle == ["save", "finalize"]
