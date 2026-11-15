#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source /home/xiao/Lekiwi/.venvs/ros2/bin/activate
cd /home/xiao/Lekiwi/ros2_ws
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-91}"
export PYTHONPATH="$PWD/src/lekiwi_ros2_bridge:${PYTHONPATH:-}"
python -m pytest src/lekiwi_ros2_bridge/test -q
