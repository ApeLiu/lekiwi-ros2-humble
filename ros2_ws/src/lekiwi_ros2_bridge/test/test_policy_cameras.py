"""Camera contracts are checked without loading weights, ROS or opening hardware."""

import importlib
from pathlib import Path
import runpy
from types import SimpleNamespace

import pytest

from test_record_worker import install_stubs


RUNTIME = Path(__file__).parents[3] / "runtime"


@pytest.fixture
def runtime(monkeypatch):
    monkeypatch.syspath_prepend(str(RUNTIME))
    return importlib.import_module("policy_validation")


def cameras():
    return {
        "front": SimpleNamespace(width=640, height=480),
        "wrist": SimpleNamespace(width=480, height=640),
    }


def features():
    return {
        "observation.images.front": SimpleNamespace(shape=(3, 480, 640)),
        "observation.images.wrist": SimpleNamespace(shape=(3, 640, 480)),
    }


def test_camera_preflight_accepts_shared_host_output_geometry(runtime):
    runtime.validate_policy_cameras(SimpleNamespace(image_features=features()), cameras())


@pytest.mark.parametrize("images,match", [
    ({"observation.images.wrist": SimpleNamespace(shape=(3, 640, 480))}, "camera names"),
    (features() | {"observation.images.extra": SimpleNamespace(shape=(3, 480, 640))}, "camera names"),
    (features() | {"observation.images.wrist": SimpleNamespace(shape=(3, 480, 640))}, "shape mismatch"),
    ({"front": SimpleNamespace(shape=(3, 480, 640))}, "feature name"),
    ({}, "camera names"),
])
def test_camera_preflight_rejects_checkpoint_mismatches(runtime, images, match):
    with pytest.raises(ValueError, match=match):
        runtime.validate_policy_cameras(SimpleNamespace(image_features=images), cameras())


@pytest.fixture
def rollout(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(RUNTIME))
    state = SimpleNamespace(cameras=cameras(), lifecycle=[], configs=[])
    state.model = SimpleNamespace(
        type="act", image_features=features(),
        input_features={"observation.state": SimpleNamespace(shape=(6,))},
        output_features={"action": SimpleNamespace(shape=(6,))},
    )
    state.cfg = dict(policy_path=str(tmp_path), policy_device="cpu", policy_duration_s=10,
                     robot_id="robot", fps=30, task="Move a cube")

    def build(config, shutdown):
        state.lifecycle.append("build")
        state.configs.append(config)
        return object()

    class Strategy:
        def __init__(self, config):
            pass

        def setup(self, context):
            state.lifecycle.append("setup")

        def run(self, context):
            state.lifecycle.append("run")

        def teardown(self, context):
            state.lifecycle.append("teardown")

    install_stubs(monkeypatch, {
        "arm_policy": dict(run_policy_with_keyboard=lambda context, strategy, shutdown: (
            strategy.setup(context), strategy.run(context), strategy.teardown(context))),
        "start_host": dict(camera_configs=lambda cfg: state.cameras),
        "lerobot.configs": dict(PreTrainedConfig=SimpleNamespace(from_pretrained=lambda path: state.model)),
        "lerobot.inference": dict(SyncInferenceConfig=SimpleNamespace),
        "lerobot.robots.lekiwi": dict(LeKiwiClientConfig=SimpleNamespace),
        "lerobot.rollout": dict(BaseStrategyConfig=SimpleNamespace, RolloutConfig=SimpleNamespace,
                                build_rollout_context=build),
        "lerobot.rollout.strategies": dict(BaseStrategy=Strategy),
        "lerobot.utils.process": dict(ProcessSignalHandler=lambda **kw: SimpleNamespace(shutdown_event=None)),
    })
    state.run = lambda: runpy.run_path(str(RUNTIME / "task_runner.py"))["policy"](state.cfg, 5575, 5576)
    return state


def test_policy_uses_shared_host_cameras(rollout):
    rollout.run()
    assert rollout.configs[0].robot.arm_only is True
    assert rollout.configs[0].robot.cameras is rollout.cameras
    assert rollout.lifecycle == ["build", "setup", "run", "teardown"]


def test_policy_rejects_camera_mismatch_before_hardware_context(rollout):
    rollout.model.image_features = {"observation.images.wrist": SimpleNamespace(shape=(3, 640, 480))}
    with pytest.raises(ValueError, match="camera names"):
        rollout.run()
    assert rollout.lifecycle == []


@pytest.mark.parametrize("field,key,shape", [
    ("input_features", "observation.state", (9,)),
    ("input_features", "observation.state", None),
    ("output_features", "action", (9,)),
    ("output_features", "action", None),
    ("output_features", "action", (1, 9)),
])
def test_policy_rejects_state_or_action_incompatibility_before_hardware(rollout, field, key, shape):
    setattr(rollout.model, field, {} if shape is None else {key: SimpleNamespace(shape=shape)})
    with pytest.raises(ValueError, match=key):
        rollout.run()
    assert rollout.lifecycle == []


def test_policy_accepts_list_feature_shapes(rollout):
    rollout.model.input_features["observation.state"].shape = [6]
    rollout.model.output_features["action"].shape = [6]
    rollout.run()
    assert rollout.lifecycle == ["build", "setup", "run", "teardown"]


def test_policy_accepts_the_single_wrist_camera_profile(rollout):
    rollout.cameras.pop("front")
    rollout.model.image_features.pop("observation.images.front")
    rollout.run()
    assert set(rollout.configs[0].robot.cameras) == {"wrist"}


def test_shared_host_camera_configs_keep_yuyv_rotation_and_output_geometry():
    camera_configs = runpy.run_path(str(RUNTIME / "start_host.py"))["camera_configs"]
    cfg = dict(fps=30, front_camera="/dev/front", wrist_camera="/dev/wrist",
               front_rotation=180, wrist_rotation=90)
    actual = camera_configs(cfg)
    assert set(actual) == {"front", "wrist"}
    assert (actual["front"].width, actual["front"].height) == (640, 480)
    assert (actual["wrist"].width, actual["wrist"].height) == (480, 640)
    assert actual["front"].rotation.value == 180
    assert actual["wrist"].rotation.value == 90
    assert all(c.fourcc == "YUYV" for c in actual.values())
    cfg["camera_roles"] = ["wrist"]
    assert set(camera_configs(cfg)) == {"wrist"}
