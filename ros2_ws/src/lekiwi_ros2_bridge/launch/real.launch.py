from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = LaunchConfiguration("config")
    host = ExecuteProcess(
        cmd=[
            # LeRobot 0.7.1 lives in the conda `lerobot` env (Python 3.12), not the
            # system Python 3.10. Use that interpreter so `start_host.py` can
            # `import lerobot`.
            "/home/liushuo/miniconda3/envs/lerobot/bin/python",
            "/home/liushuo/Lekiwi/ros2_ws/runtime/start_host.py",
            "--config",
            config,
        ],
        output="screen",
    )
    bridge = Node(
        package="lekiwi_ros2_bridge",
        executable="bridge",
        sigterm_timeout="40",
        sigkill_timeout="5",
        output="screen",
        parameters=[{"task_config": config, "allow_tasks": True}],
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("config", default_value="/home/liushuo/Lekiwi/ros2_ws/config/runtime.json"),
            host,
            bridge,
            RegisterEventHandler(OnProcessExit(target_action=host, on_exit=[EmitEvent(event=Shutdown())])),
            RegisterEventHandler(OnProcessExit(target_action=bridge, on_exit=[EmitEvent(event=Shutdown())])),
        ]
    )
