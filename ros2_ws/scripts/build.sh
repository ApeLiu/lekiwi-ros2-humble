#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source /home/xiao/Lekiwi/.venvs/ros2/bin/activate
cd /home/xiao/Lekiwi/ros2_ws
python -m colcon build --symlink-install --packages-select lekiwi_ros2_bridge
