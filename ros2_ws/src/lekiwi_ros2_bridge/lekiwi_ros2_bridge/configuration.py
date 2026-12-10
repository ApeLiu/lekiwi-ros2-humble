"""Configuration defaults shared with the ROS adapter, without ROS imports."""

import json
from pathlib import Path


def validate_expected_cameras(value) -> set[str]:
    """Validate the camera-array parameter independently of ROS type inference."""
    if not isinstance(value, (list, tuple)) or any(
        not isinstance(name, str) or name not in ("front", "wrist") for name in value
    ):
        raise ValueError("expected_cameras must be an array containing only front/wrist strings")
    names = set(value)
    if len(names) != len(value):
        raise ValueError("expected_cameras must not contain duplicate names")
    return names


def expected_cameras_from_config(config_path: str) -> list[str]:
    """Derive camera names from the caller's selected runtime configuration."""
    try:
        cfg = json.loads(Path(config_path).read_text())
    except (OSError, ValueError):
        return ["front", "wrist"]
    return [
        name
        for name in ("front", "wrist")
        if cfg.get(f"{name}_camera") is not None and cfg[f"{name}_camera"] != ""
    ]
