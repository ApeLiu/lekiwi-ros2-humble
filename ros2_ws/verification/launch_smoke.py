"""Exercise the installed mock launch with actual ROS subscribers, then stop its process group."""

import json
import os
from pathlib import Path
import signal
import subprocess
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState


def main():
    root = Path(__file__).parents[1]
    env = dict(os.environ, ROS_DOMAIN_ID="92")
    os.environ["ROS_DOMAIN_ID"] = "92"
    log_path = Path(__file__).parents[2] / "logs" / "mock-launch.log"
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log = log_path.open("w")
    process = subprocess.Popen(
        ["bash", str(root / "scripts/start.sh"), "mock"],
        env=env,
        stdout=log,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    node = None
    try:
        rclpy.init()
        node = rclpy.create_node("installed_launch_probe")
        seen = dict(joints=0, front=0, wrist=0)

        def count(name):
            def callback(_):
                seen[name] += 1

            return callback

        node.create_subscription(JointState, "/joint_states", count("joints"), 10)
        for name in ("front", "wrist"):
            node.create_subscription(
                Image, "/camera/" + name + "/image_raw", count(name), qos_profile_sensor_data
            )
        deadline = time.monotonic() + 12.0
        while time.monotonic() < deadline and not all(seen.values()) and process.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.1)
        assert all(seen.values()), (seen, process.poll(), log_path.read_text())
        print("Installed mock launch + joint and two-image topics:", json.dumps(seen))
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=10.0)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
        log.close()
    assert process.returncode in (0, 130), log_path.read_text()
    print("Launch shutdown passed:", process.returncode)


if __name__ == "__main__":
    main()
