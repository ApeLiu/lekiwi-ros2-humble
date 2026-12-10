"""Shared camera configuration for LeRobot workers; no ROS dependencies."""

from pathlib import Path


def make_camera_configs(cfg):
    """Use the same enabled cameras and output geometry on host and clients."""
    specs = {}
    for name in ("front", "wrist"):
        device = cfg.get(name + "_camera")
        if device is None or device == "":
            continue
        if isinstance(device, bool) or not isinstance(device, (str, int, Path)):
            raise ValueError(f"{name}_camera must be a device path or integer camera index")
        if isinstance(device, int) and device < 0:
            raise ValueError(f"{name}_camera index must be non-negative")
        if isinstance(device, str):
            if not device.strip():
                raise ValueError(f"{name}_camera must not be a blank device path")
            device = Path(device)
        rotation = cfg.get(name + "_rotation", 0)
        if rotation not in (0, 90, 180, 270):
            raise ValueError(f"{name}_rotation must be 0, 90, 180 or 270 degrees")
        specs[name] = (device, rotation)
    if not specs:
        return {}

    from lerobot.cameras import Cv2Rotation
    from lerobot.cameras.opencv import OpenCVCameraConfig

    rotations = {
        0: Cv2Rotation.NO_ROTATION,
        90: Cv2Rotation.ROTATE_90,
        180: Cv2Rotation.ROTATE_180,
        270: Cv2Rotation.ROTATE_270,
    }
    return {
        name: OpenCVCameraConfig(
            index_or_path=device,
            fps=cfg["fps"],
            width=320,
            height=240,
            fourcc="YUYV",
            rotation=rotations[rotation],
            warmup_s=cfg.get("camera_warmup_s", 5),
        )
        for name, (device, rotation) in specs.items()
    }


def validate_policy_cameras(policy_config, cameras):
    """Reject incompatible checkpoints before loading weights or connecting devices."""
    prefix = "observation.images."
    expected = {}
    for key, feature in (policy_config.image_features or {}).items():
        if not key.startswith(prefix):
            raise ValueError(f"Unsupported policy camera feature name: {key}")
        expected[key[len(prefix):]] = tuple(feature.shape)
    actual = {name: (3, camera.height, camera.width) for name, camera in cameras.items()}
    if set(expected) != set(actual):
        raise ValueError(
            f"Policy camera names {sorted(expected)} do not match runtime cameras {sorted(actual)}. "
            "Use a checkpoint trained with the same cameras as runtime.json."
        )
    for name, shape in expected.items():
        if shape != actual[name]:
            raise ValueError(
                f"Policy camera shape mismatch for {name}: checkpoint expects {shape}, "
                f"runtime provides {actual[name]} (C,H,W)."
            )
