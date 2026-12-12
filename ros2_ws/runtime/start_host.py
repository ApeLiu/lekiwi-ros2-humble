"""Explicit real-hardware host entry point using the vendored LeKiwi host."""

import argparse
import inspect
import json
import logging
import math
from pathlib import Path
import signal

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
    # Size after rotation. The default wrist frame is rotated to 480x640.
    default_sizes = {"front": (640, 480), "wrist": (480, 640)}
    cameras = {}
    for name in cfg.get("camera_roles", default_sizes):
        width, height = cfg.get(name + "_camera_size", default_sizes[name])
        cameras[name] = OpenCVCameraConfig(
            index_or_path=cfg[name + "_camera"],
            fps=cfg["fps"],
            width=width,
            height=height,
            fourcc=CAMERA_FOURCC,
            rotation=rotations[cfg[name + "_rotation"]],
            warmup_s=CAMERA_WARMUP_S,
        )
    return cameras


def host_config(cfg):
    """Serial control cadence is independent of dataset/camera FPS."""
    from lerobot.robots.lekiwi.config_lekiwi import LeKiwiHostConfig

    control_hz = float(cfg.get("control_hz", 60.0))
    observation_hz = float(cfg.get("observation_hz", cfg["fps"]))
    for name, value in (("control_hz", control_hz), ("observation_hz", observation_hz)):
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be finite and positive")
    return LeKiwiHostConfig(connection_time_s=cfg["host_duration_s"],
                            max_loop_freq_hz=control_hz, observation_hz=observation_hz)


def main():
    logging.basicConfig(level=logging.INFO)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True)
    args = parser.parse_args()
    cfg = json.loads(Path(args.config).read_text())
    if not Path(cfg["robot_port"]).exists():
        raise SystemExit("Configure the actual robot_port in runtime.json; no device was opened.")
    from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig
    from lerobot.robots.lekiwi.gripper import GripperConfig
    from lerobot.robots.lekiwi.lekiwi_host import LeKiwiServerConfig, main as run_host

    gripper = cfg.get("gripper")
    robot_config = LeKiwiConfig(
        port=cfg["robot_port"],
        id=cfg["robot_id"],
        cameras=camera_configs(cfg),
        use_degrees=True,
        max_relative_target=cfg["max_relative_target_degrees"],
        use_base=cfg.get("use_base", True),
        gripper=GripperConfig(**gripper) if gripper is not None else None,
    )
    if not LeKiwi(robot_config).calibration:
        raise SystemExit(
            "Robot calibration is missing. Calibrate interactively with lerobot-calibrate first."
        )
    host = host_config(cfg)

    # Translate shutdown signals into one interrupt. Subsequent launch/workbench
    # signals must not interrupt the serial writes that release torque.
    def _shutdown(_signum, _frame):
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, _shutdown)
    signal.signal(signal.SIGTERM, _shutdown)
    inspect.unwrap(run_host)(LeKiwiServerConfig(robot=robot_config, host=host, allow_calibration_prompt=False))


if __name__ == "__main__":
    main()
