#!/usr/bin/env python3
"""Wait for a live follow worker to finish device setup and send its first direct target."""

import argparse
import json
import math
import time


def follow_ready(status):
    if status.get("estop"):
        raise RuntimeError("急停已触发，跟随未就绪")
    task = status.get("task") or {}
    if status.get("mode") != "follow" or task.get("mode") != "follow" or not task.get("pid"):
        raise RuntimeError("跟随任务已退出或控制权已切换；查看任务日志 " + str(task.get("log")))
    if task.get("stopping"):
        raise RuntimeError("跟随任务正在退出")
    return bool(status.get("host_connected") and task.get("ready"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeout", type=float, default=90.0)
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout must be finite and positive")

    import rclpy
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node("lekiwi_wait_follow_ready")
    result = {"ready": False, "error": None}

    def update(message):
        try:
            result["ready"] = follow_ready(json.loads(message.data))
        except (ValueError, TypeError, AttributeError, RuntimeError) as exc:
            result["error"] = str(exc)

    subscription = node.create_subscription(String, "/lekiwi/status", update, 10)
    deadline = time.monotonic() + args.timeout
    try:
        while rclpy.ok() and not result["ready"] and not result["error"] and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if result["error"]:
            raise SystemExit(result["error"])
        if not result["ready"]:
            raise SystemExit("等待 Follow ready 超时；查看 /lekiwi/status 和跟随任务日志")
        print("Follow ready 已确认：主臂和键盘连接完成，首帧目标已发送，任务存活。", flush=True)
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
