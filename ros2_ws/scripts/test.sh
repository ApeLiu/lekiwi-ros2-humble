#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
export PATH="/usr/bin:$PATH"
cd /home/liushuo/Lekiwi/ros2_ws
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-91}"
export PYTHONPATH="$PWD/src/lekiwi_ros2_bridge:${PYTHONPATH:-}"
/usr/bin/python3.10 -m pytest src/lekiwi_ros2_bridge/test -q
