#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/local-env.sh"
cd "$workspace_dir"
exec python -m colcon build --symlink-install --packages-select lekiwi_ros2_bridge
