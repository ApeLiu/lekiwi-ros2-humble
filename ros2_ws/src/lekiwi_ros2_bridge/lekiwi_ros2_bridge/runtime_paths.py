"""Locate checkout runtime files independently of user configuration placement."""

from pathlib import Path


def runtime_workspace(source_file):
    """Find the ROS workspace from a source or installed package/launch path."""
    for directory in Path(source_file).resolve().parents:
        runtime = directory / "runtime"
        if (runtime / "start_host.py").is_file() and (runtime / "task_runner.py").is_file():
            return directory
    raise ValueError(
        "Could not locate the project's ros2_ws/runtime sources from the bridge installation. "
        "Build/install the bridge from this checkout with --symlink-install."
    )
