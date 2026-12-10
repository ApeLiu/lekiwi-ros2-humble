#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
# 显式使用系统 Python 3.10（ROS2 Humble 的 rclpy 为 cp310 编译）
export PATH="/usr/bin:$PATH"
cd /home/liushuo/Lekiwi/ros2_ws
/usr/bin/python3.10 -m colcon build --symlink-install --packages-select lekiwi_ros2_bridge
