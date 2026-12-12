"""只读检查：每个舵机总线 USB 板上，哪些舵机 ID 在应答。

只读取每个舵机的“型号”寄存器（等同 ping），不写入任何寄存器，不会让舵机受力。
舵机必须通电才会应答；只插 USB 线时输出会显示“无应答”。

用 LeRobot 环境的 Python 运行（conda lekiwi_act）：

    python check_servo_ids.py                     # 检查 /dev/lekiwi_base 和 /dev/lekiwi_leader
    python check_servo_ids.py /dev/lekiwi_base    # 只检查指定的串口（固定名字见 config/udev/99-lekiwi.rules）
"""

import argparse
import os
import sys
from pathlib import Path

# LeKiwi 的软件配置（lerobot/robots/lekiwi/lekiwi.py）里写死的 ID 布局。
ROBOT_IDS = set(range(1, 10))  # 底盘板：从臂 1~6 + 三个轮子 7/8/9
LEADER_IDS = set(range(1, 7))  # 主臂板：1~6
SCAN_IDS = range(1, 21)
DEFAULT_PORTS = ["/dev/lekiwi_base", "/dev/lekiwi_leader"]


def usb_serial(port: str) -> str:
    """串口板自己的序列号（写在板子里，换电脑、换 USB 口都不变）；读不到时返回空串。"""
    try:
        device = Path(f"/sys/class/tty/{os.path.basename(os.path.realpath(port))}/device").resolve()
        return (device / "serial").read_text().strip()
    except (OSError, ValueError):
        return ""


def usb_location(port: str) -> str:
    """串口板当前插在哪个 USB 口上，例如 3-8.3（总线 3，经集线器 8，第 3 口）。"""
    try:
        device = Path(f"/sys/class/tty/{os.path.basename(os.path.realpath(port))}/device").resolve()
        return device.name
    except (OSError, ValueError):
        return ""


def scan(port: str) -> dict[int, int]:
    from lerobot.motors import Motor, MotorNormMode, SerialMotorsBus

    motors = {f"id_{i}": Motor(i, "sts3215", MotorNormMode.RANGE_M100_100) for i in SCAN_IDS}
    bus = SerialMotorsBus(port, motors)
    # handshake=False：只打开串口，不按“必须全部到齐”的规则报错，由本脚本逐个 ID 查。
    bus.connect(handshake=False)
    try:
        found = {}
        for i in SCAN_IDS:
            model = bus.ping(i)
            if model is not None:
                found[i] = model
        return found
    finally:
        # This is a read-only scan, including cleanup. Unknown/missing IDs are
        # expected and must not trigger torque writes or discard the results.
        bus.disconnect(disable_torque=False)


def describe(found: dict[int, int], other: dict[int, int]) -> str:
    ids = set(found)
    if not ids:
        return "无应答：这块板上没有舵机回答。舵机没通电，或舵机线没接到这块板上。"
    if ROBOT_IDS <= ids:
        return "底盘 + 从臂板：ID 1~9 齐全，和软件配置一致。"
    if ids <= LEADER_IDS and not ROBOT_IDS <= set(other) and set(other) <= LEADER_IDS and other:
        return "两块板都只有 ID 1~6 应答，分不出哪块是底盘板。检查底盘板上三个轮子的舵机是否通电、接线。"
    if ids <= LEADER_IDS:
        return "像是主臂板（只有 ID 1~6）。"
    missing = sorted(ROBOT_IDS - ids)
    extra = sorted(ids - ROBOT_IDS)
    parts = []
    if missing:
        parts.append(f"底盘 + 从臂板缺少 ID {missing}")
    if extra:
        parts.append(f"多出意料之外的 ID {extra}")
    return "；".join(parts) + "。"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("ports", nargs="*", default=DEFAULT_PORTS, help="要检查的串口")
    args = parser.parse_args()

    results: dict[str, dict[int, int]] = {}
    for port in args.ports:
        print(f"===== {port} =====")
        if not Path(port).exists():
            print("  串口不存在。固定名字没生效时先运行 install-udev-rules.sh；\n"
                  "  还是不行就用 lerobot-find-port 看看板子被分到了哪个编号。\n")
            continue
        serial, location = usb_serial(port), usb_location(port)
        print(f"  板子序列号：{serial or '读不到'}    当前 USB 位置：{location or '读不到'}")
        try:
            found = scan(port)
        except ConnectionError as exc:
            print(f"  打不开串口：{exc}\n")
            continue
        results[port] = found
        if found:
            for motor_id, model in sorted(found.items()):
                print(f"  ID {motor_id:>2}  型号 {model}")
        else:
            print("  （扫描了 ID 1~20，没有任何应答）")

    print("\n===== 结论 =====")
    if not results:
        print("没有可下结论的串口。")
        return 1
    clear = True
    for port, found in results.items():
        others = [f for p, f in results.items() if p != port]
        verdict = describe(found, others[0] if others else {})
        print(f"{port}（序列号 {usb_serial(port) or '?'}）：{verdict}")
        if "分不出" in verdict or "无应答" in verdict or "缺少" in verdict:
            clear = False
    return 0 if clear else 1


if __name__ == "__main__":
    sys.exit(main())
