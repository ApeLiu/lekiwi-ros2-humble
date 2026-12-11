#!/usr/bin/env python3
"""在单个 OpenCV 窗口里同时显示 LeKiwi 的前视与腕部相机画面。

默认直接订阅桥接层转发的 JPEG：
    /camera/front/image_raw/compressed
    /camera/wrist/image_raw/compressed
加 --raw 使用 sensor_msgs/Image 原图话题。
本脚本只订阅、不打开相机设备，因此可以和 start.sh real 同时运行。
消息声明为 rgb8，显示前转成 BGR；若颜色异常可加 --no-swap。

用 ROS 侧环境运行（rclpy + cv2）：

    source ros2_ws/scripts/client-env.sh real
    python ros2_ws/scripts/dual_camera_view.py

退出按 ESC 或关闭窗口。不要用 Q——那是跟随任务里"发零速并退出"的按键。
"""

import argparse
import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image

ROLES = ("front", "wrist")
WINDOW = "LeKiwi dual camera"
FONT = cv2.FONT_HERSHEY_SIMPLEX
# BEST_EFFORT + depth 1：只保留最新一帧，避免显示落后于实时画面。
CAMERA_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.BEST_EFFORT,
)


class Viewer(Node):
    def __init__(self, no_swap, raw=False):
        super().__init__("lekiwi_dual_camera_view")
        self.no_swap = no_swap
        self.frames = {role: None for role in ROLES}
        self.stamps = {role: 0.0 for role in ROLES}
        self.counts = {role: 0 for role in ROLES}
        self.rates = {role: 0.0 for role in ROLES}
        msg_type, suffix, callback = (Image, "", self._on_image) if raw else (
            CompressedImage, "/compressed", self._on_jpeg
        )
        for role in ROLES:
            self.create_subscription(
                msg_type,
                f"/camera/{role}/image_raw{suffix}",
                lambda msg, r=role: callback(r, msg),
                CAMERA_QOS,
            )

    def _on_jpeg(self, role, msg):
        if not msg.data:
            return
        try:
            array = cv2.imdecode(np.frombuffer(msg.data, dtype=np.uint8), cv2.IMREAD_COLOR)
        except cv2.error:
            return
        if array is None:
            return
        if not self.no_swap:
            array = cv2.cvtColor(array, cv2.COLOR_RGB2BGR)
        self._store_frame(role, array)

    def _on_image(self, role, msg):
        try:
            if msg.encoding not in ("rgb8", "bgr8", "rgba8", "bgra8"):
                return
            channels = 4 if msg.encoding.endswith("a8") else 3
            array = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                msg.height, msg.width, channels
            )
        except ValueError:
            return
        if channels == 4:
            array = cv2.cvtColor(array, cv2.COLOR_RGBA2BGR if msg.encoding.startswith("rgb")
                                 else cv2.COLOR_BGRA2BGR)
        elif msg.encoding == "rgb8" and not self.no_swap:
            array = cv2.cvtColor(array, cv2.COLOR_RGB2BGR)
        self._store_frame(role, array)

    def _store_frame(self, role, array):
        self.frames[role] = np.ascontiguousarray(array)
        self.stamps[role] = time.monotonic()
        self.counts[role] += 1

    def _panel(self, role, width, stale):
        frame = self.frames[role]
        fresh = frame is not None and time.monotonic() - self.stamps[role] < stale
        if not fresh:
            frame = np.zeros((480, 640, 3), dtype=np.uint8)
        height, original_width = frame.shape[:2]
        panel = cv2.resize(frame, (width, max(1, round(height * width / original_width))))
        label = (f"{role.upper()}  {self.rates[role]:.0f} fps" if fresh
                 else f"{role.upper()}  NO SIGNAL")
        cv2.rectangle(panel, (0, 0), (width, 30), (28, 28, 28), -1)
        cv2.putText(panel, label, (12, 21), FONT, 0.62, (255, 255, 255), 1, cv2.LINE_AA)
        return panel

    def render(self, width, stale, layout):
        panels = [self._panel(role, width, stale) for role in ROLES]
        if layout == "horizontal":
            height = max(p.shape[0] for p in panels)
            panels = [
                np.pad(p, ((0, height - p.shape[0]), (0, 0), (0, 0)), constant_values=15)
                for p in panels
            ]
            return np.hstack(panels)
        width_max = max(p.shape[1] for p in panels)
        panels = [
            np.pad(p, ((0, 0), (0, width_max - p.shape[1]), (0, 0)), constant_values=15)
            for p in panels
        ]
        return np.vstack(panels)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--width", type=int, default=480, help="每路画面的显示宽度（像素）")
    parser.add_argument("--layout", choices=("horizontal", "vertical"), default="horizontal")
    parser.add_argument("--refresh", type=float, default=30.0, help="窗口刷新率上限（Hz）")
    parser.add_argument("--stale", type=float, default=2.0, help="超过多少秒没收到帧就显示 NO SIGNAL")
    parser.add_argument("--raw", action="store_true", help="订阅原图而非 JPEG，用于对照或旧版桥接")
    parser.add_argument("--no-swap", action="store_true", help="不做 RGB->BGR 转换（颜色异常时试这个）")
    parser.add_argument(
        "--close-grace", type=float, default=3.0,
        help="启动后多少秒内不判断窗口是否被关闭（默认 3s；避免窗口还没被 X 映射出来就误判）",
    )
    parser.add_argument(
        "--no-close-check", action="store_true",
        help="完全禁用窗口关闭检测，只能用 ESC 退出（某些 OpenCV GUI 后端下 WND_PROP_VISIBLE 不可靠）",
    )
    args = parser.parse_args()
    if args.width < 160 or args.refresh <= 0 or args.stale <= 0 or args.close_grace < 0:
        parser.error("width must be >= 160; refresh, stale and close-grace must be positive")

    print(
        f"Dual camera viewer: OpenCV {cv2.__version__}, DISPLAY={os.environ.get('DISPLAY')!r}, "
        f"XDG_SESSION_TYPE={os.environ.get('XDG_SESSION_TYPE')!r}, "
        f"QT_QPA_PLATFORM={os.environ.get('QT_QPA_PLATFORM')!r}",
        flush=True,
    )
    rclpy.init()
    node = Viewer(args.no_swap, raw=args.raw)
    print(f"Preview transport: {'raw' if args.raw else 'JPEG'}", flush=True)
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
    print("Dual camera viewer: ESC or close the window to quit. Q is reserved for the follow task.", flush=True)
    startup_visible = cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE)
    print(f"Window WND_PROP_VISIBLE at startup: {startup_visible}", flush=True)
    # OpenCV 4.5 的 GTK 后端不实现这个属性（实测恒返回 -1），窗口其实是可见的。
    # 负值一律视为"后端不支持"，禁用关窗检测、改用 ESC，避免打印误导性的
    # "窗口没出来"警告。>=0 的后端仍走"宽限期 + 曾可见 + 连续不可见"判断。
    close_check_supported = startup_visible >= 0
    if not close_check_supported:
        print(
            "This OpenCV GUI backend does not report WND_PROP_VISIBLE; close detection disabled. "
            "Use ESC to quit.",
            flush=True,
        )
    last_t, last_counts = time.monotonic(), dict(node.counts)
    started_at = time.monotonic()
    was_visible = False
    invisible_streak = 0
    warned = False
    reason = "ROS shutdown"
    try:
        while rclpy.ok():
            started = time.monotonic()
            # 单线程里尽量排空回调；best-effort depth=1 保证拿到的是最新帧。
            for _ in range(8):
                rclpy.spin_once(node, timeout_sec=0.0)
            now = time.monotonic()
            if now - last_t >= 1.0:
                for role in ROLES:
                    node.rates[role] = (node.counts[role] - last_counts[role]) / (now - last_t)
                    last_counts[role] = node.counts[role]
                last_t = now
            cv2.imshow(WINDOW, node.render(args.width, args.stale, args.layout))
            if cv2.waitKey(1) & 0xFF == 27:
                reason = "ESC pressed"
                break
            # WND_PROP_VISIBLE 在窗口刚创建、还没被 X 映射出来时会短暂返回 0 或 -1。
            # 早期版本据此直接退出，表现为"窗口一闪就没、日志只有两行"。
            # 现在要求：过了启动宽限期、窗口曾经可见、且连续多次不可见，才判定被关闭。
            if not args.no_close_check and close_check_supported and now - started_at >= args.close_grace:
                visible = cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE)
                if visible >= 1:
                    was_visible = True
                    invisible_streak = 0
                elif was_visible:
                    invisible_streak += 1
                    if invisible_streak >= 5:
                        reason = "window closed (WND_PROP_VISIBLE < 1)"
                        break
                elif not warned:
                    warned = True
                    print(
                        "WARNING: window still not visible after the grace period; check DISPLAY and "
                        "the OpenCV GUI backend, or pass --no-close-check.",
                        flush=True,
                    )
            time.sleep(max(0.0, 1.0 / args.refresh - (time.monotonic() - started)))
    finally:
        try:
            cv2.destroyAllWindows()
        except cv2.error:
            pass  # The window may already be gone when the user closed it.
        node.destroy_node()
        # rclpy's own SIGINT/SIGTERM handler may have shut the context down already.
        if rclpy.ok():
            rclpy.shutdown()
    print(f"Dual camera viewer stopped ({reason}).", flush=True)


if __name__ == "__main__":
    main()
