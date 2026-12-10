"""Explicit real-hardware host entry point using the unmodified official LeKiwi host."""

import argparse
import inspect
import json
import logging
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


def main():
    logging.basicConfig(level=logging.INFO)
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
        use_base=cfg.get("use_base", True),
    )
    if not LeKiwi(robot_config).calibration:
        raise SystemExit(
            "Robot calibration is missing. Calibrate interactively with lerobot-calibrate first."
        )
    host = LeKiwiHostConfig(connection_time_s=cfg["host_duration_s"], max_loop_freq_hz=cfg["fps"])

    # ROS2 launch 关闭子进程时发的是 SIGTERM，而 Python 收到 SIGTERM 会立即退出、
    # 不执行 finally —— 结果 LeKiwi.disconnect() 不跑，舵机保持力矩（关节锁死），
    # 相机也来不及 disconnect（内核留下 select() timeout 坏状态）。把 SIGTERM 转成
    # KeyboardInterrupt，就能复用官方 host 的 `except KeyboardInterrupt` + `finally`
    # 清理路径：stop_base -> disable_torque -> 相机关闭 -> ZMQ 释放。
    def _sigterm_to_interrupt(_signum, _frame):
        raise KeyboardInterrupt("SIGTERM received; shutting down cleanly")

    signal.signal(signal.SIGTERM, _sigterm_to_interrupt)
    inspect.unwrap(run_host)(LeKiwiServerConfig(robot=robot_config, host=host, allow_calibration_prompt=False))


if __name__ == "__main__":
    main()
