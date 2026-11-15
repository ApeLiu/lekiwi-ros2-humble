#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source /home/xiao/Lekiwi/.venvs/ros2/bin/activate
source /home/xiao/Lekiwi/ros2_ws/install/setup.bash
case "${1:-mock}" in
  mock) exec ros2 launch lekiwi_ros2_bridge mock.launch.py ;;
  real) exec ros2 launch lekiwi_ros2_bridge real.launch.py "config:=${2:-/home/xiao/Lekiwi/ros2_ws/config/runtime.json}" ;;
  *) echo "Usage: bash scripts/start.sh [mock|real [config.json]]" >&2; exit 2 ;;
esac
