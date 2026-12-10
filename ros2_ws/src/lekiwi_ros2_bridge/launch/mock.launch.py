from launch import LaunchDescription
from launch.actions import EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node


def generate_launch_description():
    # Separate ports ensure mock mode can never attach to the real 5555/5556 host.
    host = Node(package="lekiwi_ros2_bridge", executable="mock_host", output="screen")
    bridge = Node(
        package="lekiwi_ros2_bridge",
        executable="bridge",
        sigterm_timeout="40",
        sigkill_timeout="5",
        output="screen",
        parameters=[{
            "command_port": 5655,
            "observation_port": 5656,
            "allow_tasks": False,
            "expected_cameras": ["front", "wrist"],
        }],
    )
    return LaunchDescription(
        [
            host,
            bridge,
            RegisterEventHandler(OnProcessExit(target_action=host, on_exit=[EmitEvent(event=Shutdown())])),
            RegisterEventHandler(OnProcessExit(target_action=bridge, on_exit=[EmitEvent(event=Shutdown())])),
        ]
    )
