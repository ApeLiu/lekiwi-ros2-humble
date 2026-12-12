#!/usr/bin/env python3
"""用键盘同时控制 LeKiwi 的底盘和从臂，按键和 Ekumen 仿真（local_teleop.py）一致。

    底盘   W/S 前进/后退   A/D 左移/右移   Z/X 左转/右转
    从臂   T/G 肩摆   Y/H 肩抬   U/J 肘部   I/K 腕俯仰   O/L 腕拧转   P/; 夹爪
    空格   停车并停止从臂  Esc 或 Q   退出

按住才动，松开就停，所以每个关节用一对按键。终端只能知道键被按下、不知道何时松开，
因此按键由一个小窗口接收：窗口必须有焦点，点到别的窗口会停车并取消从臂尚未到达的目标。

从臂按住时以固定速度（默认 30°/秒）连续移动，松开后用最新反馈位置作为停止目标。速度是让舵机自己限的：目标始终放在实测位置前方一段（默认 6°，
随速度变），并跟着实测位置前移，舵机按限速匀速走过去。目标不超出实物标定范围。夹爪 60/100 每秒。
窗口里显示每个关节的实测角度和允许范围。底盘和转向速度、从臂速度、各关节的正方向都可以调：

    python ros2_ws/scripts/keyboard_teleop.py
    python ros2_ws/scripts/keyboard_teleop.py --base-speed 0.07 --turn-speed 0.45   # 仿真的默认速度
    python ros2_ws/scripts/keyboard_teleop.py --arm-speed 15                          # 从臂慢一点
    python ros2_ws/scripts/keyboard_teleop.py --invert shoulder_pan,wrist_roll        # 方向和预期相反的关节
    python ros2_ws/scripts/keyboard_teleop.py --no-servo-speed-limit                  # 不让舵机限速（排查用）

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
from PyQt5.QtWidgets import QApplication, QGridLayout, QLabel, QSizePolicy, QVBoxLayout, QWidget
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String

from lekiwi_ros2_bridge.core import JOINTS


# 按照 Ekumen ArmTeleop 的正负方向，肩摆使用 G 增、T 减。
ARM_KEYS = {
    "shoulder_pan": ("g", "t"),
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
ARM_SPEED = math.radians(30.0)  # 按住时关节移动的速度
# 舵机限速时按 0.2 秒行程估算目标超前量，限制在 4° 至 10°。
LEAD_TIME, LEAD_MIN, LEAD_MAX = 0.2, math.radians(4.0), math.radians(10.0)
ARM_LEAD = math.radians(6.0)  # 仅用位置控制时的超前上限
GRIPPER_SPEED, GRIPPER_LEAD = 60.0, 12.0
MAX_TICK = 0.1  # 窗口卡了一下时，目标最多按 0.1 秒往前走
ARM_MARGIN = math.radians(2.0)
FEEDBACK_TIMEOUT = 0.5
# 桥接层对速度的上限（BridgeNode 的 max_linear、max_angular_deg）。
MAX_BASE_SPEED, MAX_TURN_SPEED = 0.3, math.pi / 2
MAX_ARM_SPEED_DEG = 300.0
WARNING_COLOR = "color: rgb(200, 40, 40);"


def runtime_config_path(config_path=None):
    """显式选项优先，其次 RUNTIME_CONFIG，最后使用当前项目的默认配置。"""
    workspace = Path(__file__).resolve().parents[1]
    selected = config_path or os.environ.get("RUNTIME_CONFIG") or workspace / "config" / "runtime.json"
    return Path(selected).expanduser().resolve()


def read_arm_limits(config_path=None):
    """从选中机器人的标定文件读臂关节半程，再留 2° 余量。单位弧度。"""
    cfg = json.loads(runtime_config_path(config_path).read_text())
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


def direction(keys, positive, negative):
    return (positive in keys) - (negative in keys)


class KeyboardTeleop(Node):
    def __init__(self, limits, base_speed=0.05, turn_speed=0.2, invert=(), arm_speed=ARM_SPEED, servo_speed_limit=True):
        super().__init__("lekiwi_keyboard_teleop")
        self.limits = limits
        self.base_speed, self.turn_speed, self.arm_speed = base_speed, turn_speed, arm_speed
        self.invert = frozenset(invert)
        # True：速度由舵机自己限（主控把速度写进舵机）；False：只靠目标的位置往前挪。
        self.capped = servo_speed_limit
        self.lead = min(max(arm_speed * LEAD_TIME, LEAD_MIN), LEAD_MAX)
        self.base_moving = False
        self.status_ready = False
        self.status_at = self.joints_at = self.tick_at = float("-inf")
        self.positions = {}
        self.gripper_position = None
        # 按住中的关节：名字 -> [目标, 方向]。
        self.targets = {}
        # 每个关节最近一次发出去的目标：桥接层一直把它发给主控，也就是舵机此刻在追的位置。
        self.sent = {}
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

    def controls_ready(self):
        """主控在线、处于 ROS 控制模式、没有急停，而且关节位置是新的。"""
        now = monotonic()
        return self.status_ready and now - self.status_at < 2.0 and now - self.joints_at < FEEDBACK_TIMEOUT

    def send_velocity(self, x=0.0, y=0.0, turn=0.0):
        twist = Twist()
        twist.linear.x, twist.linear.y, twist.angular.z = x, y, turn
        self.base.publish(twist)

    def start(self, name, measured, sign, lead):
        """刚按下或换了方向时的起点。

        上一个目标还在实测位置前方不到 lead（松开后舵机没追上，比如被自重拉住）：从它接着走。
        从实测位置重新起算的话，新目标会比舵机正在追的还靠后，舵机就先倒退、再前进。
        """
        last = self.sent.get(name)
        ahead = sign * (last - measured) if last is not None else -math.inf
        return last if 0 < ahead <= lead else measured

    def track(self, name, measured, sign, lead, lower, upper):
        """舵机限速时，按住期间每一拍调用一次，返回这一拍要发的目标；这一拍不用发时返回 None。

        目标直接放在实测位置前方 lead 处，并跟着实测位置前移。舵机按自己的限速匀速走过去，
        按住期间一直追着移动中的目标，松开后 move_arm 会取消这段提前量。
        """
        target = self.targets.get(name)
        if sign == 0 or not math.isfinite(measured):
            self.targets.pop(name, None)
            return None
        if target is None or target[1] != sign:
            target = self.targets[name] = [self.start(name, measured, sign, lead), sign]
        # 已经在边界上还往外按：不发目标。
        if (sign > 0 and target[0] >= upper) or (sign < 0 and target[0] <= lower):
            return None
        goal = measured + sign * lead
        # 范围边界够得着时目标不越过它；实测位置已经在范围外时，按 lead 一步步往回走。
        goal = min(goal, upper) if sign > 0 else max(goal, lower)
        # 按住期间目标只朝按键的方向走：实测位置的抖动不会让目标来回退。
        target[0] = max(target[0], goal) if sign > 0 else min(target[0], goal)
        self.sent[name] = target[0]
        return target[0]

    def ramp(self, name, measured, sign, speed, lead, lower, upper):
        """不让舵机限速时（夹爪也是）：按住期间每一拍调用一次，返回这一拍要发的目标；不发时返回 None。

        舵机只会朝目标走。让目标按固定速度往前挪，并且始终领先实测位置不超过 lead，
        舵机就跟着走；实测位置不前进（被挡住、到边界）时目标停在原地。
        """
        target = self.targets.get(name)
        if sign == 0 or not math.isfinite(measured):
            self.targets.pop(name, None)
            return None
        if target is None or target[1] != sign or not -lead <= target[0] - measured <= lead:
            # 刚按下、按着时换了方向，或者实测位置离开了目标附近：从实测位置出发，不跳。
            target = self.targets[name] = [self.start(name, measured, sign, lead), sign]
        # 已经在边界上还往外按：不发目标。
        if (sign > 0 and target[0] >= upper) or (sign < 0 and target[0] <= lower):
            return None
        target[0] += sign * speed * self.dt
        # 目标领先实测位置不超过 lead：舵机跟不上或被挡住时，目标不会跑远。
        low, high = measured - lead, measured + lead
        # 范围边界够得着（6° 以内）时目标不越过它；实测位置已经在范围外时，先按 lead 一步步往回走。
        if low < upper and high > lower:
            low, high = max(low, lower), min(high, upper)
        target[0] = min(max(target[0], low), high)
        self.sent[name] = target[0]
        return target[0]

    def move_arm(self, directions, dt):
        """{关节: +1、-1 或 0（刚松开）} -> 这一拍的目标。"""
        self.dt = min(max(dt, 0.0), MAX_TICK)
        held_positions = {}
        held_gripper = None
        for name in list(self.targets):
            if directions.get(name, 0):
                continue
            self.targets.pop(name)
            if name == "gripper":
                position = self.gripper_position
                if position is not None and 0 <= position <= 100:
                    held_gripper = position
            else:
                position = self.positions.get(name, math.nan)
                # Cancelling an old lead is required even during recovery from outside the UI range.
                if math.isfinite(position):
                    held_positions[name] = position
        self.sent.update(held_positions)
        if held_gripper is not None:
            self.sent["gripper"] = held_gripper

        if self.capped:
            targets = {
                name: self.track(name, self.positions.get(name, math.nan), sign, self.lead, -limit, limit)
                for name, sign in directions.items()
                if name != "gripper"
                for limit in (self.limits[name],)
            }
        else:
            targets = {
                name: self.ramp(
                    name, self.positions.get(name, math.nan), sign, self.arm_speed, ARM_LEAD, -limit, limit
                )
                for name, sign in directions.items()
                if name != "gripper"
                for limit in (self.limits[name],)
            }
        targets = held_positions | {name: value for name, value in targets.items() if value is not None}
        if targets:
            message = JointState(name=list(targets), position=list(targets.values()))
            # 速度一起发给主控，由主控写进舵机；不让舵机限速时写 0，主控保持舵机原有的速度设置。
            message.velocity = [self.arm_speed if self.capped else 0.0] * len(targets)
            self.arm.publish(message)
        measured = self.gripper_position if isinstance(self.gripper_position, (int, float)) else math.nan
        grip = self.ramp(
            "gripper", measured, directions.get("gripper", 0), GRIPPER_SPEED, GRIPPER_LEAD, 0.0, 100.0
        )
        if grip is not None or held_gripper is not None:
            self.gripper.publish(Float64(data=grip if grip is not None else held_gripper))


def clear_controls(node, keys):
    """松开所有键：停车，并在状态有效时用当前关节位置停止跟随。"""
    keys.clear()
    if node.base_moving:
        node.send_velocity()
        node.base_moving = False
    if node.targets and node.controls_ready():
        node.move_arm({}, 0.0)
    node.targets.clear()


def apply_held_keys(node, keys):
    """按当前按着的键发一次指令。底盘持续发速度，从臂按速度连续发目标。"""
    now = monotonic()
    dt, node.tick_at = 0.0 if node.tick_at == float("-inf") else now - node.tick_at, now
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
    node.move_arm(directions, dt)


def describe_keys(keys):
    """窗口上显示当前按着的键：没车可看时（mock）靠它确认指令发出去了。"""
    if not keys:
        return "当前没有按键"
    return "正在控制：" + " ".join(sorted(key.upper() for key in keys))


def joint_text(node, name):
    """窗口上关节格子的文字：实测位置和允许范围；超出范围或没有反馈时直接说明。"""
    label = ARM_LABELS[name].split(" ")[-1]
    measured = node.gripper_position if name == "gripper" else node.positions.get(name)
    if measured is None or not math.isfinite(measured):
        return f"{label}\n没有反馈"
    if name == "gripper":
        return f"{label}\n{measured:.0f} / 100"
    limit, degrees = math.degrees(node.limits[name]), math.degrees(measured)
    text = f"{label}\n{degrees:+.0f}°（范围 ±{limit:.0f}°）"
    return text + ("\n已超出范围，只能往回走" if abs(degrees) > limit else "")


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
        unltd = "" if node.capped else "（舵机不限速）"
        self.held, self.status = QLabel(), QLabel()
        labels = [
            QLabel("底盘   W/S 前进后退    A/D 左移右移    Z/X 左转右转    空格 停止"),
            QLabel("从臂   " + "    ".join(ARM_LABELS[name] for name in ("shoulder_pan", "shoulder_lift", "elbow_flex"))),
            QLabel("       " + "    ".join(ARM_LABELS[name] for name in ("wrist_flex", "wrist_roll", "gripper"))),
            QLabel("按住才动，松开就停。Esc 或 Q 退出。底盘 "
                   f"{node.base_speed:g} 米/秒，转向 {math.degrees(node.turn_speed):.0f} 度/秒，"
                   f"从臂 {math.degrees(node.arm_speed):.0f} 度/秒{unltd}{flipped}"),
        ]
        for label in labels:
            label.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Fixed)
            layout.insertWidget(layout.count() - 1, label)

        # 每个关节一格：实测角度和允许范围。
        readout = QGridLayout()
        readout.setHorizontalSpacing(36)
        self.readout = {}
        for index, name in enumerate((*JOINTS, "gripper")):
            label = QLabel()
            label.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Fixed)
            readout.addWidget(label, index // 3, index % 3)
            self.readout[name] = label
        layout.insertLayout(layout.count() - 1, readout)

        for label in (self.held, self.status):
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
        if event.type() == QEvent.ActivationChange and not self.isActiveWindow() and rclpy.ok():
            # 焦点去了别的窗口：按键状态不可信，全部松开。
            clear_controls(self.node, self.keys)

    def closeEvent(self, event):
        if rclpy.ok():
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
        active = self.isActiveWindow()
        if not active:
            text = "点击本窗口后才能用键盘控制。"
        elif self.node.controls_ready():
            text = "已就绪，按住按键控制。"
        else:
            text = "等待主控：确认 start.sh 在运行、处于同一个 ROS 域、控制模式是 ros 且没有急停。"
        self.status.setText(text)
        self.held.setText(describe_keys(self.keys) if active else "当前没有按键（窗口没有焦点）")
        for name, label in self.readout.items():
            text = joint_text(self.node, name)
            label.setText(text)
            label.setStyleSheet(WARNING_COLOR if "已超出范围" in text or "没有反馈" in text else "")


def arm_speed_degrees(value):
    speed = float(value)
    if not math.isfinite(speed) or not 0 < speed <= MAX_ARM_SPEED_DEG:
        raise argparse.ArgumentTypeError(f"--arm-speed 必须大于 0 且不超过 {MAX_ARM_SPEED_DEG:g} 度/秒")
    return speed


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", help="与主控相同的运行配置；默认使用 RUNTIME_CONFIG 或当前项目 config/runtime.json")
    parser.add_argument("--base-speed", type=float, default=0.05, help="底盘平移速度，米/秒（仿真默认 0.07，上限 0.3）")
    parser.add_argument("--turn-speed", type=float, default=0.2, help="转向角速度，弧度/秒（仿真默认 0.45，上限 1.57）")
    parser.add_argument("--arm-speed", type=arm_speed_degrees, default=30.0,
                        help=f"从臂按住时的移动速度，度/秒（上限 {MAX_ARM_SPEED_DEG:g}）")
    parser.add_argument("--invert", default="", help="方向要反过来听的关节，用逗号分隔，例如 shoulder_pan,wrist_roll")
    parser.add_argument(
        "--no-servo-speed-limit",
        action="store_true",
        help="不把速度写进舵机，只靠目标的位置控制从臂（默认限速；实车限速不正常时用它对比）",
    )
    args = parser.parse_args()
    if not (math.isfinite(args.base_speed) and 0 < args.base_speed <= MAX_BASE_SPEED):
        parser.error(f"--base-speed 必须在 0 到 {MAX_BASE_SPEED} 之间")
    if not (math.isfinite(args.turn_speed) and 0 < args.turn_speed <= MAX_TURN_SPEED):
        parser.error(f"--turn-speed 必须在 0 到 {MAX_TURN_SPEED:.2f} 之间")
    invert = frozenset(name.strip() for name in args.invert.split(",") if name.strip())
    if invert - ARM_KEYS.keys():
        parser.error("--invert 里只能填：" + ", ".join(ARM_KEYS))

    config_path = runtime_config_path(args.config)
    try:
        limits = read_arm_limits(config_path)
    except (OSError, KeyError, TypeError, ValueError) as error:
        raise SystemExit(f"无法读取实测关节范围（配置 {config_path}）：{error}。请检查配置及对应机器人的标定。") from error
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        raise SystemExit("请在 Ubuntu 图形桌面的终端里运行。")

    app = QApplication([sys.argv[0]])
    rclpy.init()
    # Ctrl+C 到达时让 Qt 事件循环退出，退出前把底盘停住（默认行为是直接卡住或中断在半路）。
    signal.signal(signal.SIGINT, lambda *_: QCoreApplication.quit())
    node = KeyboardTeleop(
        limits,
        args.base_speed,
        args.turn_speed,
        invert,
        math.radians(args.arm_speed),
        servo_speed_limit=not args.no_servo_speed_limit,
    )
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
