import json
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context):
    # Machine-specific paths come from runtime.json: task_python selects the
    # LeRobot environment; start_host.py lives next to the config's workspace.
    config = LaunchConfiguration("config").perform(context)
    cfg = json.loads(Path(config).read_text())
    python = cfg.get("task_python", "python3")
    start_host = str(Path(config).resolve().parent.parent / "runtime" / "start_host.py")
    host = ExecuteProcess(
        cmd=[python, start_host, "--config", config],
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
    return [
        host,
        bridge,
        RegisterEventHandler(OnProcessExit(target_action=host, on_exit=[EmitEvent(event=Shutdown())])),
        RegisterEventHandler(OnProcessExit(target_action=bridge, on_exit=[EmitEvent(event=Shutdown())])),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("config", default_value="config/runtime.json"),
            OpaqueFunction(function=_launch_setup),
        ]
    )
