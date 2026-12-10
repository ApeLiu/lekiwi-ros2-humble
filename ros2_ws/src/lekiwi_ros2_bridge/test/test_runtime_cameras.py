"""Verify shared host/client camera contracts using real camera config objects."""

import importlib
import json
from pathlib import Path
import runpy
import sys
import types

import pytest


RUNTIME = Path(__file__).parents[3] / "runtime"


@pytest.fixture
def runtime_cameras(monkeypatch):
    monkeypatch.syspath_prepend(str(RUNTIME))
    return importlib.import_module("lekiwi_runtime_config")


def camera_cfg(**overrides):
    return dict(
        fps=25, front_camera="", wrist_camera="/dev/v4l/by-path/wrist",
        front_rotation=180, wrist_rotation=180, camera_warmup_s=20,
    ) | overrides


@pytest.mark.parametrize("disabled", ["", None])
def test_disabled_cameras_never_restore_upstream_defaults(runtime_cameras, disabled):
    assert runtime_cameras.make_camera_configs(camera_cfg(front_camera=disabled, wrist_camera=disabled)) == {}
    assert runtime_cameras.make_camera_configs({"fps": 25}) == {}


@pytest.mark.parametrize("source", ["/dev/v4l/by-path/wrist", Path("/dev/video4"), 0, 2])
def test_wrist_only_keeps_device_path_or_integer_and_capture_settings(runtime_cameras, source):
    from lerobot.cameras import Cv2Rotation
    from lerobot.cameras.opencv import OpenCVCameraConfig

    configs = runtime_cameras.make_camera_configs(camera_cfg(wrist_camera=source))

    assert set(configs) == {"wrist"}
    camera = configs["wrist"]
    assert isinstance(camera, OpenCVCameraConfig)
    assert camera.index_or_path == (Path(source) if isinstance(source, str) else source)
    assert (camera.width, camera.height, camera.fps, camera.fourcc) == (320, 240, 25, "YUYV")
    assert camera.rotation is Cv2Rotation.ROTATE_180
    assert camera.warmup_s == 20


@pytest.mark.parametrize("degrees,enum_name", [
    (0, "NO_ROTATION"), (90, "ROTATE_90"), (180, "ROTATE_180"), (270, "ROTATE_270"),
])
def test_rotation_maps_degrees_to_lerobot_enum(runtime_cameras, degrees, enum_name):
    from lerobot.cameras import Cv2Rotation

    cameras = runtime_cameras.make_camera_configs(camera_cfg(wrist_rotation=degrees))

    assert cameras["wrist"].rotation is getattr(Cv2Rotation, enum_name)


def test_front_and_wrist_use_same_capture_contract_when_explicitly_enabled(runtime_cameras):
    cameras = runtime_cameras.make_camera_configs(camera_cfg(front_camera=0))

    assert set(cameras) == {"front", "wrist"}
    for camera in cameras.values():
        assert (camera.width, camera.height, camera.fps, camera.fourcc, camera.warmup_s) == (
            320, 240, 25, "YUYV", 20,
        )


def policy_features(images):
    from lerobot.configs.types import FeatureType, PolicyFeature

    return types.SimpleNamespace(image_features={
        key: PolicyFeature(type=FeatureType.VISUAL, shape=shape) for key, shape in images.items()
    })


def test_policy_camera_contract_accepts_matching_wrist_and_state_only(runtime_cameras):
    cameras = runtime_cameras.make_camera_configs(camera_cfg())
    runtime_cameras.validate_policy_cameras(policy_features({"observation.images.wrist": (3, 240, 320)}), cameras)
    runtime_cameras.validate_policy_cameras(policy_features({}), {})


@pytest.mark.parametrize("images", [
    {},
    {"observation.images.front": (3, 240, 320)},
    {"observation.images.front": (3, 240, 320), "observation.images.wrist": (3, 240, 320)},
    {"wrist": (3, 240, 320)},
    {"observation.images.wrist": (3, 480, 640)},
    {"observation.images.wrist": (240, 320, 3)},
    {"observation.images.wrist": (1, 240, 320)},
])
def test_policy_camera_contract_rejects_camera_keys_and_chw_mismatch(runtime_cameras, images):
    cameras = runtime_cameras.make_camera_configs(camera_cfg())

    with pytest.raises(ValueError):
        runtime_cameras.validate_policy_cameras(policy_features(images), cameras)


def test_no_camera_runtime_rejects_visual_checkpoint(runtime_cameras):
    with pytest.raises(ValueError):
        runtime_cameras.validate_policy_cameras(
            policy_features({"observation.images.wrist": (3, 240, 320)}), {},
        )


def test_host_uses_the_same_wrist_camera_contract(runtime_cameras, tmp_path, monkeypatch):
    # Stop at host configuration dispatch. The robot substitute has calibration
    # but cannot connect; run_host only captures arguments for assertions.
    calls = []
    robot_port = tmp_path / "robot-port"
    robot_port.touch()
    cfg = camera_cfg(
        robot_port=str(robot_port), robot_id="lekiwi",
        max_relative_target_degrees=10.0, host_duration_s=60,
    )
    config_path = tmp_path / "runtime.json"
    config_path.write_text(json.dumps(cfg))
    config = lambda **kwargs: types.SimpleNamespace(**kwargs)

    def robot(config):
        assert not hasattr(config, "connect")
        return types.SimpleNamespace(calibration={"calibrated": True})

    stubs = {
        "lerobot.robots.lekiwi": dict(LeKiwi=robot, LeKiwiConfig=config),
        "lerobot.robots.lekiwi.config_lekiwi": dict(LeKiwiHostConfig=config),
        "lerobot.robots.lekiwi.lekiwi_host": dict(LeKiwiServerConfig=config, main=calls.append),
    }
    for full, attrs in stubs.items():
        for index in range(1, len(full.split("."))):
            name = ".".join(full.split(".")[:index])
            if name not in sys.modules:
                stub = types.ModuleType(name)
                stub.__path__ = []
                monkeypatch.setitem(sys.modules, name, stub)
        stub = types.ModuleType(full)
        stub.__path__ = []
        stub.__dict__.update(attrs)
        monkeypatch.setitem(sys.modules, full, stub)
    monkeypatch.setattr(sys, "argv", ["start_host.py", "--config", str(config_path)])

    runpy.run_path(str(RUNTIME / "start_host.py"), run_name="__main__")

    assert len(calls) == 1
    assert calls[0].robot.cameras == runtime_cameras.make_camera_configs(cfg)
    assert set(calls[0].robot.cameras) == {"wrist"}
