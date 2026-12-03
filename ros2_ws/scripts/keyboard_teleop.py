#!/usr/bin/env python3
"""用键盘同时控制 LeKiwi 的底盘和从臂，按键和 Ekumen 仿真（local_teleop.py）一致。

    底盘   W/S 前进/后退   A/D 左移/右移   Z/X 左转/右转
    从臂   T/G 肩摆   Y/H 肩抬   U/J 肘部   I/K 腕俯仰   O/L 腕拧转   P/; 夹爪
    空格   底盘停车        Esc 或 Q   退出

按住才动，松开就停，所以每个关节用一对按键。终端只能知道键被按下、不知道何时松开，
因此按键由一个小窗口接收：窗口必须有焦点，点到别的窗口会立即停车。

从臂每次在实测位置上加一小步，步长 3°，每秒最多 8 步；目标始终夹在实物标定范围内。
夹爪每次 4/100。底盘和转向速度、各关节的正方向都可以在命令行上调，例如：

    python ros2_ws/scripts/keyboard_teleop.py
    python ros2_ws/scripts/keyboard_teleop.py --base-speed 0.07 --turn-speed 0.45   # 仿真的默认速度
    python ros2_ws/scripts/keyboard_teleop.py --invert shoulder_pan,wrist_roll        # 方向和预期相反的关节

需要主控已经在运行（start.sh real 或 mock），并在同一个 ROS 域里：

    source ros2_ws/scripts/client-env.sh mock
    python ros2_ws/scripts/keyboard_teleop.py
"""

import argparse
import json
import math
import os
from pathlib import Path
import signal
import sys
from time import monotonic

from geometry_msgs.msg import Twist
from PyQt5.QtCore import QCoreApplication, QEvent, Qt, QTimer
from PyQt5.QtWidgets import QApplication, QLabel, QSizePolicy, QVBoxLayout, QWidget
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String

from lekiwi_ros2_bridge.core import JOINTS


# 与仿真一致：每对按键里前一个让关节增大（肩摆是 T 增、G 减）。
ARM_KEYS = {
    "shoulder_pan": ("t", "g"),
    "shoulder_lift": ("y", "h"),
    "elbow_flex": ("u", "j"),
    "wrist_flex": ("i", "k"),
    "wrist_roll": ("o", "l"),
    "gripper": ("p", ";"),
}
ARM_LABELS = {
    "shoulder_pan": "T/G 肩摆",
    "shoulder_lift": "Y/H 肩抬",
    "elbow_flex": "U/J 肘部",
    "wrist_flex": "I/K 腕俯仰",
    "wrist_roll": "O/L 腕拧转",
    "gripper": "P/; 夹爪",
}
MOTION_KEYS = set("wasdzx" + "".join("".join(pair) for pair in ARM_KEYS.values()))
ARM_STEP = math.radians(3.0)
ARM_REPEAT_INTERVAL = 0.12
ARM_MARGIN = math.radians(2.0)
GRIPPER_STEP = 4.0
FEEDBACK_TIMEOUT = 0.5
# 桥接层对速度的上限（BridgeNode 的 max_linear、max_angular_deg）。
MAX_BASE_SPEED, MAX_TURN_SPEED = 0.3, math.pi / 2


def read_arm_limits():
    """从整车标定文件读每个臂关节相对中位的半程，再留 2° 余量。单位弧度。"""
    workspace = Path(__file__).resolve().parents[1]
    cfg = json.loads((workspace / "config" / "runtime.json").read_text())
    cache = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache")).expanduser()
    hf_home = Path(os.environ.get("HF_HOME", cache / "huggingface")).expanduser()
    lerobot_home = Path(os.environ.get("HF_LEROBOT_HOME", hf_home / "lerobot")).expanduser()
    calib_dir = Path(os.environ.get("HF_LEROBOT_CALIBRATION", lerobot_home / "calibration")).expanduser()
    calib = json.loads((calib_dir / "robots" / "lekiwi" / (cfg["robot_id"] + ".json")).read_text())
    limits = {}
    for id_, name in enumerate(JOINTS, 1):
        arm = calib["arm_" + name]
        low, high = arm["range_min"], arm["range_max"]
        if arm["id"] != id_ or not 0 <= low < high <= 4095 or (name == "wrist_roll" and (low == 0 or high == 4095)):
            raise ValueError(f"{name} 的实物标定范围无效，请核对标定文件。")
        # LeRobot expresses degrees relative to the midpoint of the measured tick range.
        limits[name] = (high - low) * math.pi / 4095 - ARM_MARGIN
        if limits[name] <= 0:
            raise ValueError(f"{name} 的标定范围太小，无法留出安全余量。")
    return limits


def step_target(current, limit, change):
    """从当前位置走一步，不越过 ±limit。位置已超出范围时只允许往回走。"""
    if math.isfinite(current):
        if abs(current) <= limit:
            return max(-limit, min(limit, current + change))
        if abs(current) <= limit + ARM_MARGIN and current * change < 0:
            return current + change
    raise ValueError("当前位置已到键盘联调边界。请尝试向中间移动，或核对关节姿态。")


def direction(keys, positive, negative):
    return (positive in keys) - (negative in keys)


class KeyboardTeleop(Node):
    def __init__(self, limits, base_speed=0.05, turn_speed=0.2, invert=()):
        super().__init__("lekiwi_keyboard_teleop")
        self.limits = limits
        self.base_speed, self.turn_speed = base_speed, turn_speed
        self.invert = frozenset(invert)
        self.base_moving = False
        self.status_ready = False
        self.status_at = self.joints_at = self.gripper_at = self.last_step = float("-inf")
        self.positions = {}
        self.gripper_position = None
        self.base = self.create_publisher(Twist, "/cmd_vel", 10)
        self.arm = self.create_publisher(JointState, "/arm/joint_commands", 10)
        self.gripper = self.create_publisher(Float64, "/lekiwi/gripper/command", 10)
        self.create_subscription(String, "/lekiwi/status", self.on_status, 10)
        self.create_subscription(JointState, "/joint_states", self.on_joints, 10)
        self.create_subscription(Float64, "/lekiwi/gripper/state", self.on_gripper, 10)

    def on_status(self, message):
        try:
            status = json.loads(message.data)
            self.status_ready = status["host_connected"] and status["mode"] == "ros" and not status["estop"]
        except (ValueError, KeyError, TypeError):
            self.status_ready = False
        self.status_at = monotonic()

    def on_joints(self, message):
        if len(message.name) == len(message.position):
            self.positions = dict(zip(message.name, message.position))
            self.joints_at = monotonic()

    def on_gripper(self, message):
        self.gripper_position = message.data
        self.gripper_at = monotonic()

    def controls_ready(self):
        """主控在线、处于 ROS 控制模式、没有急停，而且关节位置是新的。"""
        now = monotonic()
        return self.status_ready and now - self.status_at < 2.0 and now - self.joints_at < FEEDBACK_TIMEOUT

    def send_velocity(self, x=0.0, y=0.0, turn=0.0):
        twist = Twist()
        twist.linear.x, twist.linear.y, twist.angular.z = x, y, turn
        self.base.publish(twist)

    def move_arm(self, directions):
        """{关节: +1 或 -1} -> 每个关节在实测位置上加一步；一步之间至少隔 ARM_REPEAT_INTERVAL。"""
        now = monotonic()
        if now - self.last_step < ARM_REPEAT_INTERVAL:
            return
        self.last_step = now

        targets = {}
        for name, delta in directions.items():
            if name == "gripper":
                position = self.gripper_position
                if now - self.gripper_at < FEEDBACK_TIMEOUT and position is not None and 0 <= position <= 100:
                    goal = max(0.0, min(100.0, position + GRIPPER_STEP * delta))
                    self.gripper.publish(Float64(data=goal))
                continue
            try:
                targets[name] = step_target(self.positions.get(name, float("nan")), self.limits[name], ARM_STEP * delta)
            except ValueError:
                # 到了边界或没有这个关节的位置：不动它，其他关节照常。
                continue
        if targets:
            self.arm.publish(JointState(name=list(targets), position=list(targets.values())))


def clear_controls(node, keys):
    """松开所有键：清掉按键状态，底盘在走就发停车。"""
    keys.clear()
    if node.base_moving:
        node.send_velocity()
        node.base_moving = False


def apply_held_keys(node, keys):
    """按当前按着的键发一次指令。底盘持续发速度，从臂按步进发目标。"""
    if not node.controls_ready():
        clear_controls(node, keys)
        return
    x, y = direction(keys, "w", "s"), direction(keys, "a", "d")
    turn = direction(keys, "z", "x")
    # 斜着走时保持线速度不超标。
    scale = node.base_speed / max(1.0, math.hypot(x, y))
    moving = bool(x or y or turn)
    if moving or node.base_moving:
        node.send_velocity(x * scale, y * scale, turn * node.turn_speed)
    node.base_moving = moving

    directions = {}
    for name, pair in ARM_KEYS.items():
        delta = direction(keys, *pair)
        if delta:
            directions[name] = -delta if name in node.invert else delta
    if directions:
        node.move_arm(directions)


def describe_keys(keys):
    """窗口上显示当前按着的键：没车可看时（mock）靠它确认指令发出去了。"""
    if not keys:
        return "当前没有按键"
    return "正在控制：" + " ".join(sorted(key.upper() for key in keys))


class ControlWindow(QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.keys = set()
        self.setWindowTitle("LeKiwi 键盘控制")
        self.setFocusPolicy(Qt.StrongFocus)
        layout = QVBoxLayout(self)
        # 文字行不跟着窗口拉伸，多余的空白留在最下面。
        layout.addStretch()
        flipped = "，已反向：" + "、".join(sorted(node.invert)) if node.invert else ""
        self.held, self.status = QLabel(), QLabel()
        labels = [
            QLabel("底盘   W/S 前进后退    A/D 左移右移    Z/X 左转右转    空格 停车"),
            QLabel("从臂   " + "    ".join(ARM_LABELS[name] for name in ("shoulder_pan", "shoulder_lift", "elbow_flex"))),
            QLabel("       " + "    ".join(ARM_LABELS[name] for name in ("wrist_flex", "wrist_roll", "gripper"))),
            QLabel("按住才动，松开就停。Esc 或 Q 退出。底盘 "
                   f"{node.base_speed:g} 米/秒，转向 {math.degrees(node.turn_speed):.0f} 度/秒{flipped}"),
            self.held,
            self.status,
        ]
        for label in labels:
            label.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Fixed)
            layout.insertWidget(layout.count() - 1, label)

    def keyPressEvent(self, event):
        if event.isAutoRepeat():
            return
        key = event.key()
        if key in (Qt.Key_Escape, Qt.Key_Q) or key == Qt.Key_C and event.modifiers() & Qt.ControlModifier:
            self.close()
        elif key == Qt.Key_Space:
            clear_controls(self.node, self.keys)
        elif Qt.Key_Exclam <= key <= Qt.Key_AsciiTilde:
            # 可打印的 ASCII（空格除外，它只用来停车）。字符一律按小写算，所以 Shift+W 也是 W。
            character = chr(key).lower()
            if character in MOTION_KEYS and self.isActiveWindow():
                self.keys.add(character)
                apply_held_keys(self.node, self.keys)

    def keyReleaseEvent(self, event):
        if event.isAutoRepeat():
            return
        if Qt.Key_Space < event.key() <= Qt.Key_AsciiTilde:
            # 可打印的 ASCII（空格除外，它只用来停车）。字符一律按小写算，所以 Shift+W 也是 W。
            self.keys.discard(chr(event.key()).lower())
            if self.isActiveWindow() and rclpy.ok():
                apply_held_keys(self.node, self.keys)

    def showEvent(self, event):
        # 窗口刚显示或从最小化恢复时主动要焦点：没有焦点时按键不生效，照这个状态操作会以为车没反应。
        super().showEvent(event)
        self.raise_()
        self.activateWindow()

    def changeEvent(self, event):
        super().changeEvent(event)
        if event.type() == QEvent.ActivationChange and not self.isActiveWindow():
            # 焦点去了别的窗口：按键状态不可信，全部松开。
            clear_controls(self.node, self.keys)

    def closeEvent(self, event):
        clear_controls(self.node, self.keys)
        super().closeEvent(event)

    def update_control(self):
        if not rclpy.ok():
            self.close()
            return
        # 每次把桥接节点发来的状态、关节位置、夹爪位置收干净，再按当前按键发指令。
        for _ in range(5):
            rclpy.spin_once(self.node, timeout_sec=0)
        if self.isActiveWindow():
            apply_held_keys(self.node, self.keys)
        else:
            clear_controls(self.node, self.keys)
        if not self.isActiveWindow():
            text = "点击本窗口后才能用键盘控制。"
        elif self.node.controls_ready():
            text = "已就绪，按住按键控制。"
        else:
            text = "等待主控：确认 start.sh 在运行、处于同一个 ROS 域、控制模式是 ros 且没有急停。"
        self.status.setText(text)
        self.held.setText(describe_keys(self.keys) if self.isActiveWindow() else "当前没有按键（窗口没有焦点）")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--base-speed", type=float, default=0.05, help="底盘平移速度，米/秒（仿真默认 0.07，上限 0.3）")
    parser.add_argument("--turn-speed", type=float, default=0.2, help="转向角速度，弧度/秒（仿真默认 0.45，上限 1.57）")
    parser.add_argument("--invert", default="", help="方向要反过来听的关节，用逗号分隔，例如 shoulder_pan,wrist_roll")
    args = parser.parse_args()
    if not (math.isfinite(args.base_speed) and 0 < args.base_speed <= MAX_BASE_SPEED):
        parser.error(f"--base-speed 必须在 0 到 {MAX_BASE_SPEED} 之间")
    if not (math.isfinite(args.turn_speed) and 0 < args.turn_speed <= MAX_TURN_SPEED):
        parser.error(f"--turn-speed 必须在 0 到 {MAX_TURN_SPEED:.2f} 之间")
    invert = frozenset(name.strip() for name in args.invert.split(",") if name.strip())
    if invert - ARM_KEYS.keys():
        parser.error("--invert 里只能填：" + ", ".join(ARM_KEYS))

    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        raise SystemExit("请在 Ubuntu 图形桌面的终端里运行。")
    try:
        limits = read_arm_limits()
    except (OSError, KeyError, ValueError) as error:
        raise SystemExit(f"无法读取实测关节范围：{error}。整车要先标定。") from error

    app = QApplication([sys.argv[0]])
    rclpy.init()
    # Ctrl+C 到达时让 Qt 事件循环退出，退出前把底盘停住（默认行为是直接卡住或中断在半路）。
    signal.signal(signal.SIGINT, lambda *_: QCoreApplication.quit())
    node = KeyboardTeleop(limits, args.base_speed, args.turn_speed, invert)
    window = ControlWindow(node)
    window.show()
    timer = QTimer(window)
    timer.timeout.connect(window.update_control)
    timer.start(25)
    try:
        app.exec_()
    finally:
        try:
            clear_controls(node, window.keys)
            # 让停车指令先发出去再关闭 ROS；桥接层自己也会在 0.3 秒没有指令后停车。
            for _ in range(5):
                rclpy.spin_once(node, timeout_sec=0.02)
        finally:
            if rclpy.ok():
                rclpy.shutdown()
            node.destroy_node()


if __name__ == "__main__":
    main()
