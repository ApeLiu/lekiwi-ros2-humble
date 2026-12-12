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
from launch_ros.parameter_descriptions import ParameterValue

from lekiwi_ros2_bridge.runtime_paths import runtime_workspace


def _launch_setup(context):
    # Config profiles may live anywhere; executables belong to this checkout.
    workspace = runtime_workspace(__file__)
    config = str(Path(LaunchConfiguration("config").perform(context)).expanduser().resolve())
    cfg = json.loads(Path(config).read_text())
    python = cfg.get("task_python", "python3")
    start_host = str(workspace / "runtime" / "start_host.py")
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
        parameters=[{
            "task_config": config,
            "task_python": python,
            "task_runner": cfg.get("task_runner") or str(workspace / "runtime" / "task_runner.py"),
            "task_log_dir": cfg.get("task_log_dir") or str(workspace.parent / "logs" / "tasks"),
            "allow_tasks": True,
            # JSON string also permits [] without ROS guessing a float-array type.
            "expected_cameras_json": ParameterValue(
                json.dumps(cfg.get("camera_roles", ["front", "wrist"])), value_type=str
            ),
            "frequency": float(cfg.get("control_hz", 60.0)),
            "observation_timeout": float(cfg.get("observation_timeout_s", 0.5)),
            # 0 = no global Goal_Speed cap during follow (see core.FOLLOW_ARM_SPEED).
            "follow_arm_speed": cfg.get("follow_arm_speed", 0.0),
        }],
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
