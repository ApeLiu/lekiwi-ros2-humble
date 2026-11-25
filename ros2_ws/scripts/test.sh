#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/local-env.sh"
cd "$workspace_dir"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-91}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$workspace_dir/log/ros}"
export PYTHONPATH="$PWD/src/lekiwi_ros2_bridge:${PYTHONPATH:-}"
exec python -m pytest src/lekiwi_ros2_bridge/test -q
