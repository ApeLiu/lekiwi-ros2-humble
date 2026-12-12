"""Real ROS graph plus synthetic ZeroMQ host; no serial device is opened."""

import json
import math
import socket
import threading
import time
from queue import Queue

import cv2
import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import CompressedImage, Image, JointState
from std_msgs.msg import Float64
from std_srvs.srv import SetBool, Trigger
import zmq

from lekiwi_ros2_bridge.bridge_node import BridgeNode
from lekiwi_ros2_bridge.freshness import stamp, command_packet, unpack_command
from lekiwi_ros2_bridge.core import POSITION_KEYS


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.mark.parametrize("camera_roles", [["front", "wrist"], ["wrist"]])
def test_ros_commands_images_timeout_and_estop(camera_roles):
    ports = [free_port() for _ in range(6)]
    stop = threading.Event()
    received = Queue()
    ready = threading.Event()

    def host():
        ctx = zmq.Context()
        command, obs = ctx.socket(zmq.PULL), ctx.socket(zmq.PUSH)
        command.bind(f"tcp://127.0.0.1:{ports[0]}")
        obs.bind(f"tcp://127.0.0.1:{ports[1]}")
        obs.setsockopt(zmq.SNDHWM, 2)
        state = dict(zip(POSITION_KEYS, [10.0, 20.0, 30.0, 40.0, 50.0, 60.0]))
        state.update({"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0})
        rgb = np.zeros((32, 32, 3), dtype=np.uint8)
        rgb[:, :, 0] = 255
        jpeg = cv2.imencode(".jpg", rgb)[1].tobytes()
        ready.set()
        try:
            while not stop.is_set():
                while command.poll(0):
                    action, _ = unpack_command(command.recv_json(), .5)
                    received.put(action)
                    state.update(action)
                try:
                    obs.send_multipart(
                        [json.dumps(state | {"_cams": camera_roles, "_lekiwi": stamp()}).encode(), *([jpeg] * len(camera_roles))],
                        zmq.NOBLOCK,
                    )
                except zmq.Again:
                    pass
                stop.wait(0.015)
        finally:
            command.close(0)
            obs.close(0)
            ctx.term()

    thread = threading.Thread(target=host)
    thread.start()
    assert ready.wait(2.0)
    rclpy.init()
    bridge = BridgeNode(
        parameter_overrides=[
            Parameter(n, value=v)
            for n, v in zip(
                [
                    "command_port",
                    "observation_port",
                    "record_command_port",
                    "record_observation_port",
                    "policy_command_port",
                    "policy_observation_port",
                ],
                ports,
            )
        ] + [Parameter("expected_cameras", value=camera_roles)]
    )
    probe = Node("lekiwi_integration_probe")
    executor = SingleThreadedExecutor()
    executor.add_node(bridge)
    executor.add_node(probe)
    images, preview, joints, gripper = [], [], [], []
    probe.create_subscription(Image, f"/camera/{camera_roles[0]}/image_raw", images.append, qos_profile_sensor_data)
    probe.create_subscription(
        CompressedImage, f"/camera/{camera_roles[0]}/image_raw/compressed", preview.append, qos_profile_sensor_data
    )
    probe.create_subscription(JointState, "/joint_states", joints.append, 10)
    probe.create_subscription(Float64, "/lekiwi/gripper/state", gripper.append, 10)
    twist_pub = probe.create_publisher(Twist, "/cmd_vel", 10)
    arm_pub = probe.create_publisher(JointState, "/arm/joint_commands", 10)

    def until(predicate, timeout=4.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
            if predicate():
                return
        pytest.fail("Timed out waiting for ROS result")

    def latest():
        items = []
        while not received.empty():
            items.append(received.get())
        return items

    try:
        until(lambda: len(images) > 2 and preview and joints and gripper)
        assert received.empty(), "Connecting must not send actuator commands"
        assert images[-1].encoding == "rgb8"
        assert images[-1].data[0] > 200 and images[-1].data[2] < 30
        assert preview[-1].format == "rgb8; jpeg compressed rgb8"
        assert preview[-1].header.frame_id == camera_roles[0] + "_camera_optical_frame"
        assert bytes(preview[-1].data[:2]) == b"\xff\xd8"
        decoded = cv2.imdecode(np.frombuffer(preview[-1].data, dtype=np.uint8), cv2.IMREAD_COLOR)
        assert decoded[0, 0, 0] > 200 and decoded[0, 0, 2] < 30
        assert joints[-1].position[0] == pytest.approx(math.radians(10.0))
        assert len(joints[-1].name) == 5 and gripper[-1].data == 60.0
        twist = Twist()
        twist.linear.x = 0.12
        twist.angular.z = math.pi / 2
        twist_pub.publish(twist)
        actions = []
        until(lambda: actions.extend(latest()) or any(a["x.vel"] == 0.12 for a in actions))
        assert next(a for a in actions if a["x.vel"] == 0.12)["theta.vel"] == pytest.approx(90.0)
        targets = JointState()
        targets.name = ["shoulder_pan"]
        targets.position = [math.pi / 2]
        arm_pub.publish(targets)
        until(lambda: joints[-1].position[0] == pytest.approx(math.pi / 2))
        until(lambda: bridge.controller.action(time.monotonic())["x.vel"] == 0.0)
        client = probe.create_client(SetBool, "/lekiwi/estop")
        assert client.wait_for_service(2.0)
        req = SetBool.Request()
        req.data = True
        future = client.call_async(req)
        until(future.done)
        assert future.result().success
        twist_pub.publish(twist)
        until(lambda: bridge.controller.stopped)
        assert bridge.controller.action(time.monotonic())["x.vel"] == 0.0
        # A retired recording process may finish encoding after ROS has regained control.
        # Its exit must not cancel the new ROS command.
        from unittest.mock import patch

        bridge.controller.estop(False, time.monotonic())
        bridge.controller.twist(0.1, 0.0, 0.0, time.monotonic())
        with (
            patch.object(bridge.tasks, "mode", "record"),
            patch.object(bridge.tasks, "finished", return_value=True),
        ):
            bridge._tick()
        assert bridge.controller.action(time.monotonic())["x.vel"] == 0.1

        if camera_roles == ["wrist"]:
            bridge.allow_tasks = True
            start_follow = probe.create_client(Trigger, "/lekiwi/start_follow")
            stop_follow = probe.create_client(Trigger, "/lekiwi/stop_follow")
            with patch.object(bridge.tasks, "start") as start_worker, zmq.Context() as relay:
                command = relay.socket(zmq.PUSH)
                observation = relay.socket(zmq.PULL)
                command.connect(f"tcp://127.0.0.1:{ports[2]}")
                observation.connect(f"tcp://127.0.0.1:{ports[3]}")
                try:
                    future = start_follow.call_async(Trigger.Request())
                    until(future.done)
                    assert future.result().success
                    start_worker.assert_called_once_with("follow")
                    until(lambda: observation.poll(0))
                    state = json.loads(observation.recv_multipart()[0])
                    state[POSITION_KEYS[2]] = 25.0
                    state["x.vel"] = 0.1
                    command.send_json(command_packet({key: value for key, value in state.items() if key != "_cams" and key != "_lekiwi"}))
                    until(lambda: joints[-1].position[2] == pytest.approx(math.radians(25.0)))
                    # Follow commands relay the keyboard base velocity (bounded + watchdog protected).
                    assert bridge.controller.action(time.monotonic())["x.vel"] == 0.1
                    future = stop_follow.call_async(Trigger.Request())
                    until(future.done)
                    assert future.result().success and bridge.controller.mode == "ros"
                finally:
                    command.close(0)
                    observation.close(0)
    finally:
        bridge.close()
        executor.remove_node(bridge)
        executor.remove_node(probe)
        bridge.destroy_node()
        probe.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
        stop.set()
        thread.join(timeout=3.0)
