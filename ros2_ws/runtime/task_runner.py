"""Python3.12 worker for ROS-owned follow, recording or ACT rollout; no ROS imports."""

import argparse
from contextlib import ExitStack
import json
import math
from pathlib import Path
import signal


def connect_leader(stack, cfg):
    from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

    leader = SO101Leader(SO101LeaderConfig(port=cfg["leader_port"], id=cfg["leader_id"], use_degrees=True))
    if not leader.calibration:
        raise ValueError("SO101 calibration is missing. Calibrate the leader interactively first.")
    stack.callback(lambda: leader.disconnect() if leader.is_connected else None)
    leader.connect(calibrate=False)
    if not leader.is_calibrated:
        raise ValueError("Leader hardware calibration does not match; calibrate the leader first.")
    return leader


def follow(cfg, command_port, observation_port):
    from lerobot.robots.lekiwi import LeKiwiClient, LeKiwiClientConfig
    from lerobot.utils.cycle_timer import CycleTimer
    if cfg.get("follow_keyboard_base", False):
        from lerobot.teleoperators.keyboard import KeyboardTeleop, KeyboardTeleopConfig

    robot = LeKiwiClient(
        LeKiwiClientConfig(
            remote_ip="127.0.0.1",
            id=cfg["robot_id"],
            port_zmq_cmd=command_port,
            port_zmq_observations=observation_port,
            cameras={},
            keyboard_invert_strafe=cfg.get("keyboard_invert_strafe", False),
        )
    )
    stopped_base = dict.fromkeys(("x.vel", "y.vel", "theta.vel"), 0.0)
    joint_keys = robot.action_features.keys() - stopped_base.keys()
    # 软启动：从臂以有限角速度（follow_catchup_speed，度/秒；夹爪按 0~100 的开度算）
    # 从当前姿势追上主臂，之后直通跟随。主臂在什么姿势都能启动，无需手动对齐。
    catchup_speed = float(cfg.get("follow_catchup_speed", 60.0))
    if not math.isfinite(catchup_speed) or catchup_speed <= 0:
        raise ValueError("follow_catchup_speed must be finite and positive")
    step = catchup_speed / cfg["fps"]
    # 主从臂某一关节的机械零位不一致时，只补偿该关节，不改舵机 EEPROM 标定。
    # 键使用完整的动作名，例如 arm_shoulder_pan.pos；正值表示增大从臂目标角度。
    offsets = cfg.get("follow_joint_offsets_degrees", {})
    if not isinstance(offsets, dict) or not offsets.keys() <= joint_keys:
        raise ValueError("follow_joint_offsets_degrees contains an unknown arm joint")
    offsets = {key: float(value) for key, value in offsets.items()}
    if not all(math.isfinite(value) for value in offsets.values()):
        raise ValueError("follow_joint_offsets_degrees must contain finite numbers")
    if offsets:
        print("Follow joint offsets (degrees): " + ", ".join(
            f"{key}={value:+.1f}" for key, value in sorted(offsets.items())
        ), flush=True)
    timer = CycleTimer(cfg["fps"], records_data=False)
    caught_up = False
    with ExitStack() as stack:
        leader = connect_leader(stack, cfg)
        robot.connect()
        stack.callback(robot.disconnect)
        keyboard = None
        if cfg.get("follow_keyboard_base", False):
            keyboard = KeyboardTeleop(KeyboardTeleopConfig())
            keyboard.connect()
            stack.callback(keyboard.disconnect)
            if not keyboard.is_connected:
                raise RuntimeError("Keyboard base control requires a working X11/pynput keyboard session")
            print("Keyboard base: W/S forward/back, A/D strafe, Z/X rotate, tap R/F speed up/down; release to stop", flush=True)
        # 只在启动时读一次观测（软启动的起点）。之后每个周期不再等观测包：
        # 等一个包最多 polling_timeout_ms（默认 15ms），直通后跟随延迟更低。
        observation = robot.get_observation()
        if not joint_keys <= observation.keys() or not all(math.isfinite(observation[key]) for key in joint_keys):
            raise RuntimeError("Missing or invalid initial follower joint feedback; no commands sent")
        current = {key: float(observation[key]) for key in joint_keys}
        print("Follow catch-up from: " + ", ".join(
            f"{key.removeprefix('arm_').removesuffix('.pos')}={value:+.1f}"
            for key, value in sorted(current.items())
        ), flush=True)
        while True:
            timer.tick()
            base_command = stopped_base
            if keyboard is not None:
                pressed = keyboard.get_action()
                if robot.teleop_keys["quit"] in pressed:
                    robot.send_action(current | stopped_base)
                    raise KeyboardInterrupt
                base_command = robot._from_keyboard_to_base_action(pressed)
            goals = {f"arm_{key}": float(value) for key, value in leader.get_action().items()}
            if goals.keys() != joint_keys or not all(math.isfinite(value) for value in goals.values()):
                raise ValueError("Invalid SO101 leader joint readings")
            goals = {key: value + offsets.get(key, 0.0) for key, value in goals.items()}
            if not caught_up:
                if any(abs(goals[key] - current[key]) > step for key in joint_keys):
                    # 追赶阶段：每周期向主臂目标前进一步，速度不超过 step。
                    current = {
                        key: current[key] + max(-step, min(step, goals[key] - current[key]))
                        for key in joint_keys
                    }
                    robot.send_action(current | base_command)
                    timer.wait()
                    continue
                caught_up = True
                mode = "leader + keyboard base" if keyboard is not None else "leader only, base stationary"
                print(f"Follow ready: {mode}", flush=True)
            current = goals
            robot.send_action(current | base_command)
            timer.wait()


def record(cfg, command_port, observation_port):
    from start_host import camera_configs

    from lerobot.configs.video import RGBEncoderConfig
    from lerobot.datasets import LeRobotDataset
    from lerobot.processor import make_default_processors
    from lerobot.robots.lekiwi import LeKiwiClient, LeKiwiClientConfig
    from lerobot.scripts.lerobot_record import record_loop
    from lerobot.teleoperators.keyboard import KeyboardTeleop, KeyboardTeleopConfig
    from lerobot.utils.constants import ACTION, OBS_STR
    from lerobot.utils.feature_utils import hw_to_dataset_features

    root = Path(cfg["dataset_root"])
    if root.exists():
        raise ValueError("Dataset already exists; choose a new dataset_root before starting another session")
    if cfg["task"].startswith("请修改"):
        raise ValueError("Set a meaningful task description in config/runtime.json before recording")
    robot = LeKiwiClient(
        LeKiwiClientConfig(
            remote_ip="127.0.0.1",
            id=cfg["robot_id"],
            port_zmq_cmd=command_port,
            port_zmq_observations=observation_port,
            cameras=camera_configs(cfg),
            keyboard_invert_strafe=cfg.get("keyboard_invert_strafe", False),
        )
    )
    keyboard = KeyboardTeleop(KeyboardTeleopConfig())
    events = dict(stop_recording=False, exit_early=False, rerecord_episode=False)

    def stop(*_):
        events["stop_recording"] = True
        events["exit_early"] = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    processors = make_default_processors()
    dataset = None
    try:
        with ExitStack() as stack:
            for device in (robot, keyboard):
                stack.callback(lambda d=device: d.disconnect() if d.is_connected else None)
                device.connect()
            leader = connect_leader(stack, cfg)
            features = hw_to_dataset_features(robot.action_features, ACTION)
            features.update(hw_to_dataset_features(robot.observation_features, OBS_STR))
            dataset = LeRobotDataset.create(
                repo_id=cfg["dataset_repo_id"],
                root=root,
                fps=cfg["fps"],
                features=features,
                robot_type=robot.name,
                use_videos=True,
                image_writer_threads=4,
                video_backend="pyav",
                rgb_encoder=RGBEncoderConfig(vcodec="h264"),
            )
            common = dict(
                robot=robot,
                events=events,
                fps=cfg["fps"],
                teleop=[leader, keyboard],
                teleop_action_processor=processors[0],
                robot_action_processor=processors[1],
                robot_observation_processor=processors[2],
                single_task=cfg["task"],
                display_data=False,
            )
            print("Recording ready: leader + keyboard, local dataset:", root, flush=True)
            for episode in range(cfg["episodes"]):
                if events["stop_recording"]:
                    break
                record_loop(**common, dataset=dataset, control_time_s=cfg["episode_time_s"])
                if dataset.has_pending_frames():
                    dataset.save_episode()
                if events["stop_recording"]:
                    break
                if episode + 1 < cfg["episodes"]:
                    print("Reset scene; this interval is not recorded", flush=True)
                    record_loop(**common, control_time_s=cfg["reset_time_s"])
    finally:
        if dataset is not None:
            dataset.finalize()
            print("Dataset finalized locally:", root, flush=True)


def policy(cfg, command_port, observation_port):
    from lerobot.configs import PreTrainedConfig
    from lerobot.inference import SyncInferenceConfig
    from lerobot.robots.lekiwi import LeKiwiClientConfig
    from lerobot.rollout import BaseStrategyConfig, RolloutConfig, build_rollout_context
    from lerobot.rollout.strategies import BaseStrategy
    from lerobot.utils.process import ProcessSignalHandler

    path = Path(cfg["policy_path"])
    if not path.is_dir():
        raise ValueError("policy_path must be a local pretrained_model directory")
    policy_config = PreTrainedConfig.from_pretrained(path)
    if policy_config.type != "act":
        raise ValueError("This runtime supports ACT deployment only")
    policy_config.pretrained_path = path
    policy_config.device = cfg["policy_device"]
    robot = LeKiwiClientConfig(
        remote_ip="127.0.0.1",
        id=cfg["robot_id"],
        port_zmq_cmd=command_port,
        port_zmq_observations=observation_port,
    )
    config = RolloutConfig(
        robot=robot,
        policy=policy_config,
        strategy=BaseStrategyConfig(),
        inference=SyncInferenceConfig(),
        fps=cfg["fps"],
        task=cfg["task"],
        duration=cfg["policy_duration_s"],
    )
    signals = ProcessSignalHandler(use_threads=True)
    context = build_rollout_context(config, signals.shutdown_event)
    strategy = BaseStrategy(config.strategy)
    try:
        strategy.setup(context)
        strategy.run(context)
    finally:
        strategy.teardown(context)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=["follow", "record", "policy"], required=True)
    parser.add_argument("--config", required=True)
    parser.add_argument("--command-port", type=int, required=True)
    parser.add_argument("--observation-port", type=int, required=True)
    args = parser.parse_args()
    cfg = json.loads(Path(args.config).read_text())
    if args.mode == "follow":
        signal.signal(signal.SIGTERM, signal.default_int_handler)
        try:
            follow(cfg, args.command_port, args.observation_port)
        except KeyboardInterrupt:
            print("Follow stopped", flush=True)
    elif args.mode == "record":
        record(cfg, args.command_port, args.observation_port)
    else:
        policy(cfg, args.command_port, args.observation_port)


if __name__ == "__main__":
    main()
