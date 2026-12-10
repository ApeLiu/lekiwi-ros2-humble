"""Python3.12 worker for ROS-owned LeRobot recording or ACT rollout; no ROS imports."""

import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import signal


def record(cfg, command_port, observation_port):
    from lerobot.configs.video import RGBEncoderConfig
    from lerobot.datasets import LeRobotDataset
    from lerobot.processor import KeyboardToBaseActionProcessorStep, make_default_processors
    from lerobot.robots.lekiwi import LeKiwiClient, LeKiwiClientConfig
    from lerobot.scripts.lerobot_record import record_loop
    from lerobot.teleoperators.composite import CompositeTeleoperator
    from lerobot.teleoperators.keyboard import KeyboardTeleop, KeyboardTeleopConfig
    from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig
    from lerobot.utils.constants import ACTION, OBS_STR
    from lerobot.utils.feature_utils import hw_to_dataset_features

    root = Path(cfg["dataset_root"])
    if root.exists():
        raise ValueError("Dataset already exists; choose a new dataset_root before starting another session")
    if cfg["task"].startswith("请修改"):
        raise ValueError("Set a meaningful task description in config/runtime.json before recording")
    # Cameras are optional: without front/wrist configured in runtime.json, run
    # a state-only dataset (no video) so real-time teleop works with no cameras.
    use_videos = bool(cfg.get("front_camera") or cfg.get("wrist_camera"))
    client_kwargs = dict(
        remote_ip="127.0.0.1",
        id=cfg["robot_id"],
        port_zmq_cmd=command_port,
        port_zmq_observations=observation_port,
    )
    if not use_videos:
        client_kwargs["cameras"] = {}
    else:
        # The client does not open cameras itself; it receives JPEG frames from
        # the host over ZMQ. But its `config.cameras` width/height define the
        # dataset image feature shapes, so they MUST match what the host sends
        # (start_host.py configures both cameras at width=320, height=240,
        # fourcc=YUYV, with front_rotation/wrist_rotation applied). Build a
        # matching client-side camera config here so shapes line up.
        from lerobot.cameras import Cv2Rotation
        from lerobot.cameras.opencv import OpenCVCameraConfig

        _rot = {
            0: Cv2Rotation.NO_ROTATION,
            90: Cv2Rotation.ROTATE_90,
            180: Cv2Rotation.ROTATE_180,
            270: Cv2Rotation.ROTATE_270,
        }
        client_kwargs["cameras"] = {
            name: OpenCVCameraConfig(
                index_or_path=Path(cfg[name + "_camera"]),
                fps=cfg["fps"],
                width=320,
                height=240,
                fourcc="YUYV",
                rotation=_rot[cfg[name + "_rotation"]],
            )
            for name in ("front", "wrist")
            if cfg.get(name + "_camera")
        }
    robot = LeKiwiClient(LeKiwiClientConfig(**client_kwargs))
    leader = SO101Leader(SO101LeaderConfig(port=cfg["leader_port"], id=cfg["leader_id"], use_degrees=True))
    if not leader.calibration:
        raise ValueError("SO101 calibration is missing. Calibrate the leader interactively before recording.")
    keyboard = KeyboardTeleop(KeyboardTeleopConfig())
    # The leader arm drives the 6 arm joints (prefix "arm_" so its `shoulder_pan.pos`
    # maps to the robot's `arm_shoulder_pan.pos`); the keyboard drives the base
    # (x/y/theta velocity, prefix ""). CompositeTeleoperator is a Teleoperator, so
    # record_loop() actually reads actions from it (a bare list was skipped).
    teleop = CompositeTeleoperator(
        devices=[(leader, "arm_"), (keyboard, "")],
        mapping=KeyboardToBaseActionProcessorStep(),
    )
    events = dict(stop_recording=False, exit_early=False, rerecord_episode=False)

    def stop(*_):
        events["stop_recording"] = True
        events["exit_early"] = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    processors = make_default_processors(teleop=teleop, robot=robot)
    dataset = None
    try:
        with ExitStack() as stack:
            for device in (robot, teleop):
                stack.callback(lambda d=device: d.disconnect() if d.is_connected else None)
                if device is teleop:
                    # calibrate=False: the leader is already calibrated and written to its
                    # motor EEPROM; a calibrate=True would restart the interactive homing flow.
                    device.connect(calibrate=False)
                    if not leader.is_calibrated:
                        raise ValueError(
                            "Leader hardware calibration does not match; calibrate before recording."
                        )
                else:
                    device.connect()
            features = hw_to_dataset_features(robot.action_features, ACTION)
            features.update(hw_to_dataset_features(robot.observation_features, OBS_STR))
            dataset = LeRobotDataset.create(
                repo_id=cfg["dataset_repo_id"],
                root=root,
                fps=cfg["fps"],
                features=features,
                robot_type=robot.name,
                use_videos=use_videos,
                image_writer_threads=4,
                video_backend="pyav",
                rgb_encoder=RGBEncoderConfig(vcodec="h264"),
            )
            common = dict(
                robot=robot,
                events=events,
                fps=cfg["fps"],
                teleop=teleop,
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


def teleop(cfg, command_port, observation_port):
    """Pure real-time teleop: drive the follower from the leader arm + keyboard,
    with no dataset written and no dataset_root check. Runs until Ctrl+C."""
    from lerobot.processor import KeyboardToBaseActionProcessorStep, make_default_processors
    from lerobot.robots.lekiwi import LeKiwiClient, LeKiwiClientConfig
    from lerobot.scripts.lerobot_record import record_loop
    from lerobot.teleoperators.composite import CompositeTeleoperator
    from lerobot.teleoperators.keyboard import KeyboardTeleop, KeyboardTeleopConfig
    from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

    # No cameras: state-only teleop (matches the camera-disabled config).
    robot = LeKiwiClient(
        LeKiwiClientConfig(
            remote_ip="127.0.0.1",
            id=cfg["robot_id"],
            port_zmq_cmd=command_port,
            port_zmq_observations=observation_port,
            cameras={},
        )
    )
    leader = SO101Leader(SO101LeaderConfig(port=cfg["leader_port"], id=cfg["leader_id"], use_degrees=True))
    if not leader.calibration:
        raise ValueError("SO101 calibration is missing. Calibrate the leader interactively before recording.")
    keyboard = KeyboardTeleop(KeyboardTeleopConfig())
    teleop = CompositeTeleoperator(
        devices=[(leader, "arm_"), (keyboard, "")],
        mapping=KeyboardToBaseActionProcessorStep(),
    )
    events = dict(stop_recording=False, exit_early=False, rerecord_episode=False)

    def stop(*_):
        events["stop_recording"] = True
        events["exit_early"] = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    processors = make_default_processors(teleop=teleop, robot=robot)
    with ExitStack() as stack:
        for device in (robot, teleop):
            stack.callback(lambda d=device: d.disconnect() if d.is_connected else None)
            if device is teleop:
                device.connect(calibrate=False)
                if not leader.is_calibrated:
                    raise ValueError(
                        "Leader hardware calibration does not match; calibrate before recording."
                    )
            else:
                device.connect()
        print("Teleop ready: leader + keyboard (no recording). Ctrl+C to stop.", flush=True)
        # Run one open-ended loop; Ctrl+C sets exit_early and breaks out.
        record_loop(
            robot=robot,
            events=events,
            fps=cfg["fps"],
            teleop=teleop,
            teleop_action_processor=processors[0],
            robot_action_processor=processors[1],
            robot_observation_processor=processors[2],
            control_time_s=cfg.get("teleop_time_s", 3600.0),
            single_task=cfg["task"],
            display_data=False,
        )
    print("Teleop stopped.", flush=True)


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
    parser.add_argument("--mode", choices=["record", "policy", "teleop"], required=True)
    parser.add_argument("--config", required=True)
    parser.add_argument("--command-port", type=int, required=True)
    parser.add_argument("--observation-port", type=int, required=True)
    args = parser.parse_args()
    cfg = json.loads(Path(args.config).read_text())
    if args.mode == "record":
        record(cfg, args.command_port, args.observation_port)
    elif args.mode == "teleop":
        teleop(cfg, args.command_port, args.observation_port)
    else:
        policy(cfg, args.command_port, args.observation_port)


if __name__ == "__main__":
    main()
