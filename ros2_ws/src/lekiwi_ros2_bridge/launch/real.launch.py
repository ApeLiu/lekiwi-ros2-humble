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
            "/home/xiao/miniconda3/envs/lerobot/bin/python",
            "/home/xiao/Lekiwi/ros2_ws/runtime/start_host.py",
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
            DeclareLaunchArgument("config", default_value="/home/xiao/Lekiwi/ros2_ws/config/runtime.json"),
            host,
            bridge,
            RegisterEventHandler(OnProcessExit(target_action=host, on_exit=[EmitEvent(event=Shutdown())])),
            RegisterEventHandler(OnProcessExit(target_action=bridge, on_exit=[EmitEvent(event=Shutdown())])),
        ]
    )
