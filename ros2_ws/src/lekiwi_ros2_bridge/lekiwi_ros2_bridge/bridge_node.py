"""ROS graph adapter. Never imports LeRobot or opens a serial device."""

import json
import math
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image, JointState
from std_msgs.msg import Float64, String
from std_srvs.srv import SetBool, Trigger

from .core import Controller, JOINTS, POSITION_KEYS, FOLLOW_ARM_SPEED, parse_header
from .freshness import source_time
from .transport import Transport
from .tasks import TaskManager


def camera_roles(expected, encoded):
    """JSON avoids ROS inferring [] as an array of the wrong element type."""
    roles = json.loads(encoded) if encoded else expected
    if (not isinstance(roles, list) or any(name not in ("front", "wrist") for name in roles)
            or len(roles) != len(set(roles))):
        raise ValueError("expected cameras must be a list of unique front/wrist roles")
    return set(roles)


class BridgeNode(Node):
    def __init__(self, **kwargs):
        super().__init__("lekiwi_bridge", **kwargs)
        defaults = dict(
            host="127.0.0.1",
            command_port=5555,
            observation_port=5556,
            record_command_port=5565,
            record_observation_port=5566,
            policy_command_port=5575,
            policy_observation_port=5576,
            frequency=60.0,
            # deg/s cap on the arm servos during follow; 0 lifts it (see core.py).
            follow_arm_speed=FOLLOW_ARM_SPEED,
            command_timeout=0.3,
            observation_timeout=0.5,
            max_linear=0.3,
            max_angular_deg=90.0,
            expected_cameras=["front", "wrist"],
            expected_cameras_json="",
            # Empty task paths resolve from the runtime config (see TaskManager.start).
            task_config="config/runtime.json",
            allow_tasks=False,
            task_python="",
            task_runner="",
            task_log_dir="",
        )
        values = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        self.controller = Controller(
            **{
                k: values[k]
                for k in ("command_timeout", "observation_timeout", "max_linear", "max_angular_deg", "follow_arm_speed")
            }
        )
        if values["frequency"] <= 0 or not math.isfinite(values["frequency"]):
            raise ValueError("frequency must be finite and positive")
        self.transport = Transport(
            **{
                k: values[k]
                for k in (
                    "host",
                    "command_port",
                    "observation_port",
                    "record_command_port",
                    "record_observation_port",
                    "policy_command_port",
                    "policy_observation_port",
                )
            }
        )
        self.expected_cameras = camera_roles(values["expected_cameras"], values["expected_cameras_json"])
        self.tasks = TaskManager(
            values["task_python"],
            values["task_runner"],
            values["task_config"],
            values["task_log_dir"],
            (values["record_command_port"], values["record_observation_port"]),
            (values["policy_command_port"], values["policy_observation_port"]),
        )
        self.task_config, self.allow_tasks = values["task_config"], values["allow_tasks"]
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.gripper_pub = self.create_publisher(Float64, "/lekiwi/gripper/state", 10)
        self.velocity_pub = self.create_publisher(TwistStamped, "/lekiwi/base_velocity", 10)
        self.status_pub = self.create_publisher(String, "/lekiwi/status", 10)
        self.image_pubs = {
            name: self.create_publisher(Image, f"/camera/{name}/image_raw", qos_profile_sensor_data)
            for name in ("front", "wrist")
        }
        preview_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.preview_pubs = {
            name: self.create_publisher(CompressedImage, f"/camera/{name}/image_raw/compressed", preview_qos)
            for name in self.image_pubs
        }
        self.create_subscription(
            Twist,
            "/cmd_vel",
            lambda m: self._command(
                self.controller.twist, m.linear.x, m.linear.y, m.angular.z, time.monotonic()
            ),
            10,
        )
        self.create_subscription(JointState, "/arm/joint_commands", self._arm, 10)
        self.create_subscription(
            Float64,
            "/lekiwi/gripper/command",
            lambda m: self._command(self.controller.gripper, m.data, time.monotonic()),
            10,
        )
        self.create_service(SetBool, "/lekiwi/estop", self._estop)
        for mode, label in [("follow", "follow"), ("record", "recording"), ("policy", "policy")]:
            self.create_service(
                Trigger, "/lekiwi/start_" + label, lambda req, res, name=mode: self._start_task(name, res)
            )
            self.create_service(
                Trigger, "/lekiwi/stop_" + label, lambda req, res, name=mode: self._stop_task(name, res)
            )
        for mode in ("ros", "record", "policy"):
            self.create_service(
                Trigger, "/lekiwi/use_" + mode, lambda req, res, name=mode: self._select(name, res)
            )
        self.timer = self.create_timer(1.0 / values["frequency"], self._tick)
        self.status_timer = self.create_timer(1.0, self._status)
        self.closed = False
        self.get_logger().info("Bridge ready; waiting for fresh host observations and explicit commands.")

    def _command(self, method, *args):
        try:
            method(*args)
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=2.0)

    def _arm(self, message):
        # position in radians. velocity (rad/s), when given, is one speed cap for every joint of the message;
        # the host writes it into the servos.
        try:
            speed = math.degrees(message.velocity[0]) if len(message.velocity) else 0.0
            if len(message.velocity) not in (0, len(message.name)) or len(set(message.velocity)) > 1:
                raise ValueError("velocity must hold one speed (rad/s) for every joint, or be empty")
            self.controller.arm(message.name, message.position, time.monotonic(), speed)
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=2.0)

    def _select(self, mode, response):
        try:
            if self.tasks is not None:
                self.tasks.stop()
            self.transport.flush_commands()
            self.controller.select(mode, time.monotonic())
            response.success, response.message = True, "Control mode: " + mode
        except ValueError as exc:
            response.success, response.message = False, str(exc)
        return response

    def _estop(self, request, response):
        if self.tasks is not None:
            self.tasks.stop()
        self.transport.flush_commands()
        self.controller.estop(request.data, time.monotonic())
        response.success = True
        response.message = (
            "Emergency stop latched" if request.data else "Released; ROS mode, waiting for new commands"
        )
        return response

    def _start_task(self, mode, response):
        try:
            if not self.allow_tasks:
                raise ValueError(
                    "Task execution is disabled; enable allow_tasks only after configuring real hardware/model"
                )
            now = time.monotonic()
            if (
                self.controller.stopped
                or now - self.controller.observed_at > self.controller.observation_timeout
            ):
                raise ValueError("Release emergency stop and establish a fresh host connection first")
            self.tasks.start(mode)
            self.transport.flush_commands()
            self.controller.select(mode, now)
            response.success, response.message = (
                True,
                "Task process started; monitor /lekiwi/status and " + str(self.tasks.log_path),
            )
        except ValueError as exc:
            response.success, response.message = False, str(exc)
        return response

    def _stop_task(self, mode, response):
        if self.controller.mode != mode:
            response.success, response.message = False, "Requested task is not the active control source"
            return response
        return self._select("ros", response)

    def _publish_observation(self, state, images, jpegs):
        stamp = self.get_clock().now().to_msg()
        msg = JointState()
        msg.header.stamp = stamp
        msg.name = list(JOINTS)
        msg.position = [math.radians(state[key]) for key in POSITION_KEYS[:5]]
        self.joint_pub.publish(msg)
        grip = Float64()
        grip.data = state["arm_gripper.pos"]
        self.gripper_pub.publish(grip)
        velocity = TwistStamped()
        velocity.header.stamp = stamp
        velocity.header.frame_id = "base_link"
        velocity.twist.linear.x, velocity.twist.linear.y = state["x.vel"], state["y.vel"]
        velocity.twist.angular.z = math.radians(state["theta.vel"])
        self.velocity_pub.publish(velocity)
        for name, jpeg in jpegs.items():
            frame_id = name + "_camera_optical_frame"
            preview = self.preview_pubs[name]
            if preview.get_subscription_count():
                compressed = CompressedImage()
                compressed.header.stamp = stamp
                compressed.header.frame_id = frame_id
                # The LeKiwi host passes an RGB array directly to OpenCV's JPEG encoder.
                compressed.format = "rgb8; jpeg compressed rgb8"
                compressed.data = jpeg
                preview.publish(compressed)
            raw = self.image_pubs[name]
            image = images.get(name)
            if image is None or not raw.get_subscription_count():
                continue
            msg = Image()
            msg.header.stamp = stamp
            msg.header.frame_id = frame_id
            msg.height, msg.width = image.shape[:2]
            # Upstream host JPEG-encodes RGB arrays with OpenCV; imdecode restores those RGB array values.
            # Match the official LeKiwiClient exactly; do not apply another channel swap.
            msg.encoding, msg.is_bigendian, msg.step = "rgb8", False, image.shape[1] * 3
            msg.data = image.tobytes()
            raw.publish(msg)

    def _tick(self):
        now = time.monotonic()
        observation_to_publish = None
        # Retire task ownership before accepting a reconnect packet or queued worker commands.
        # A recovered stream may supply state again, but task motion requires an explicit restart.
        if (self.controller.mode in ("follow", "record", "policy")
                and now - self.controller.observed_at > self.controller.observation_timeout):
            self.get_logger().warning("Host observation stream timed out; stopped task and returned control to ROS")
            self._select("ros", Trigger.Response())
        elif self.controller.follow_expired(now):
            self.get_logger().warning("Follow input timed out; stopped following and returned control to ROS")
            self._select("ros", Trigger.Response())
        frames = self.transport.receive_observation()
        if frames:
            try:
                if len(frames[0]) > 16384:
                    raise ValueError("Observation header too large")
                sampled_at = source_time(json.loads(frames[0]), self.controller.observation_timeout)
                state, names = parse_header(frames)
                if set(names) != self.expected_cameras:
                    raise ValueError("Host camera list differs from expected_cameras")
                jpegs = dict(zip(names, frames[1:]))
                for name, jpeg in jpegs.items():
                    if not jpeg or len(jpeg) > 8_000_000:
                        raise ValueError("Invalid JPEG size")
                self.controller.observe(state, sampled_at)
                observation_to_publish = state, jpegs
                relay = "record" if self.controller.mode == "follow" else self.controller.mode
                self.transport.relay_observation(relay, frames)
            except (ValueError, cv2.error) as exc:
                self.get_logger().warning("Rejected observation: " + str(exc), throttle_duration_sec=2.0)
        for source, command, sampled_at, expires_at in self.transport.external_commands():
            now = time.monotonic()
            if source == "record" and self.controller.mode == "follow":
                source = "follow"
            self.controller.external(source, command, now, sampled_at=sampled_at, expires_at=expires_at)
        if self.tasks is not None:
            retired_mode = self.tasks.mode
            if self.tasks.finished() and self.controller.mode == retired_mode and not self.controller.stopped:
                self.transport.flush_commands()
                self.controller.select("ros", now)
        now = time.monotonic()
        action = self.controller.action(now)
        if action is not None:
            moving_base = any(action.get(key, 0.0) != 0.0 for key in ("x.vel", "y.vel", "theta.vel"))
            # Stationary-base arm targets still belong to the producer's lease.
            # A measured parking hold (commanded_at=-inf) may receive a new stamp.
            forwarding_target = self.controller.mode != "ros" and math.isfinite(self.controller.commanded_at)
            preserve_lease = moving_base or forwarding_target
            self.transport.send_action(
                action, sampled_at=self.controller.commanded_at if preserve_lease else None,
                max_age=self.controller.command_timeout,
                expires_at=self.controller.command_expires_at if preserve_lease else None,
            )
        # Commands use the newest valid state before any image work. Compressed
        # previews forward the original JPEG; decode only for actual raw subscribers.
        if observation_to_publish is not None:
            state, jpegs = observation_to_publish
            images = {}
            for name, jpeg in jpegs.items():
                if not self.image_pubs[name].get_subscription_count():
                    continue
                try:
                    image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
                    if image is None or max(image.shape[:2]) > 4096:
                        raise ValueError("Invalid JPEG image")
                    images[name] = image
                except (ValueError, cv2.error) as exc:
                    self.get_logger().warning("Rejected raw image: " + str(exc), throttle_duration_sec=2.0)
            self._publish_observation(state, images, jpegs)

    def _status(self):
        msg = String()
        age = time.monotonic() - self.controller.observed_at
        msg.data = json.dumps(
            dict(
                mode=self.controller.mode,
                estop=self.controller.stopped,
                host_age_s=round(age, 3) if math.isfinite(age) else None,
                host_connected=age <= self.controller.observation_timeout,
                task=self.tasks.status() if self.tasks else None,
            )
        )
        self.status_pub.publish(msg)

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.timer.cancel()
        self.status_timer.cancel()
        if self.tasks is not None:
            self.tasks.stop()
        self.controller.estop(True, time.monotonic())
        action = self.controller.action(time.monotonic())
        if action is not None:
            self.transport.send_action(action)
        self.transport.close()
        if self.tasks is not None:
            self.tasks.close()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BridgeNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
