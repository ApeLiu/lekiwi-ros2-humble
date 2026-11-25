"""Explicit real-hardware host entry point using the unmodified official LeKiwi host."""

import argparse
import inspect
import json
from pathlib import Path

# connect() waits this long for each camera's first frame. The default of 1 s is too short for
# the USB cameras: they open fine but time out before the first frame (measured 2026-11-25).
CAMERA_WARMUP_S = 5
# The USB cameras (Sonix 0c45:6340) offer uncompressed YUYV only; MJPG is refused.
CAMERA_FOURCC = "YUYV"


def camera_configs(cfg: dict) -> dict:
    """The host's camera settings, shared with the camera check script."""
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
            index_or_path=cfg[name + "_camera"],
            fps=cfg["fps"],
            # Size after rotation. The wrist camera is mounted sideways: it captures 640x480,
            # which the cameras support, and the frames are rotated to 480x640.
            width=640 if name == "front" else 480,
            height=480 if name == "front" else 640,
            fourcc=CAMERA_FOURCC,
            rotation=rotations[cfg[name + "_rotation"]],
            warmup_s=CAMERA_WARMUP_S,
        )
        for name in ("front", "wrist")
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True)
    args = parser.parse_args()
    cfg = json.loads(Path(args.config).read_text())
    if not Path(cfg["robot_port"]).exists():
        raise SystemExit("Configure the actual robot_port in runtime.json; no device was opened.")
    from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig
    from lerobot.robots.lekiwi.config_lekiwi import LeKiwiHostConfig
    from lerobot.robots.lekiwi.lekiwi_host import LeKiwiServerConfig, main as run_host

    robot_config = LeKiwiConfig(
        port=cfg["robot_port"],
        id=cfg["robot_id"],
        cameras=camera_configs(cfg),
        use_degrees=True,
        max_relative_target=cfg["max_relative_target_degrees"],
    )
    if not LeKiwi(robot_config).calibration:
        raise SystemExit(
            "Robot calibration is missing. Calibrate interactively with lerobot-calibrate first."
        )
    host = LeKiwiHostConfig(connection_time_s=cfg["host_duration_s"], max_loop_freq_hz=cfg["fps"])
    inspect.unwrap(run_host)(LeKiwiServerConfig(robot=robot_config, host=host))


if __name__ == "__main__":
    main()
