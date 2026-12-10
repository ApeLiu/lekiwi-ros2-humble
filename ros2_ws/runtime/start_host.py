"""Explicit real-hardware host entry point using the unmodified official LeKiwi host."""

import argparse
import inspect
import json
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True)
    args = parser.parse_args()
    cfg = json.loads(Path(args.config).read_text())
    if not Path(cfg["robot_port"]).exists():
        raise SystemExit("Configure the actual robot_port in runtime.json; no device was opened.")
    from lerobot.cameras import Cv2Rotation
    from lerobot.cameras.opencv import OpenCVCameraConfig
    from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig
    from lerobot.robots.lekiwi.config_lekiwi import LeKiwiHostConfig
    from lerobot.robots.lekiwi.lekiwi_host import LeKiwiServerConfig, main as run_host

    rotations = {
        0: Cv2Rotation.NO_ROTATION,
        90: Cv2Rotation.ROTATE_90,
        180: Cv2Rotation.ROTATE_180,
        270: Cv2Rotation.ROTATE_270,
    }
    # Cameras are optional: leave front_camera / wrist_camera empty strings in
    # runtime.json to run without cameras (teleop-only). Fill them back in to
    # re-enable capture.
    cameras = {}
    for name in ("front", "wrist"):
        index_or_path = cfg.get(name + "_camera", "")
        if index_or_path:
            cameras[name] = OpenCVCameraConfig(
                # Accept either an integer index or a device path (e.g. a stable
                # /dev/v4l/by-path/... symlink). Wrap in Path so OpenCV treats it
                # as a device path rather than an integer index.
                index_or_path=Path(index_or_path),
                fps=cfg["fps"],
                # Both Sonix cameras share a single USB 2.0 hub and neither
                # supports MJPG (they fall back to uncompressed YUYV). YUYV at
                # 640x480@25fps saturates the USB 2.0 bus, so the second camera
                # gets zero frames. 320x240@25fps keeps both cameras fed and
                # matches the resolution used in the Section 8 sim deliverable.
                width=320,
                height=240,
                fourcc="YUYV",
                rotation=rotations[cfg[name + "_rotation"]],
                # The Sonix cameras need a few seconds before they deliver a first
                # frame (seen as "Timed out waiting for frame" with the default 1s).
                warmup_s=cfg.get("camera_warmup_s", 5),
            )
    robot_config = LeKiwiConfig(
        port=cfg["robot_port"],
        id=cfg["robot_id"],
        cameras=cameras,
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
