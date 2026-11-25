#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/local-env.sh"
source "$workspace_dir/install/setup.bash"
case "${1:-mock}" in
  mock)
    export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-92}"
    # Humble's setup sets this to 0 when it was unset.
    export ROS_LOCALHOST_ONLY=1
    export ROS_LOG_DIR="${ROS_LOG_DIR:-$workspace_dir/log/ros}"
    exec ros2 launch lekiwi_ros2_bridge mock.launch.py
    ;;
  real) exec ros2 launch lekiwi_ros2_bridge real.launch.py "config:=${2:-$workspace_dir/config/runtime.json}" ;;
  *) echo "Usage: bash scripts/start.sh [mock|real [config.json]]" >&2; exit 2 ;;
esac
