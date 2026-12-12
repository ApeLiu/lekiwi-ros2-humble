#!/usr/bin/env python3
"""释放 LeKiwi 舵机力矩，退出遥操后可以直接用手掰动/收纳手臂。

host 正常退出时 `LeKiwi.disconnect()` 会写 `Torque_Enable=0`（配置
`disable_torque_on_disconnect=True`）。但如果 host 是被 SIGTERM 直接杀掉、
没走到 `finally`，舵机会一直保持力矩，表现为"退出后关节仍锁死"。
本脚本直接打开串口补写一次 Torque_Enable=0，不改标定、不改目标位置、
不重新上电。

!! 安全：力矩释放后肩抬关节会带着整条手臂因重力下垂。运行前请用手托住从臂，
   并确认机械臂行程范围内没有障碍物。

用 conda `lekiwi_act` 的 Python 运行（不要加 ROS 环境变量；只需独占串口）：

    python ros2_ws/scripts/release_arm_torque.py               # 从臂 + 底盘，需确认
    python ros2_ws/scripts/release_arm_torque.py --yes         # 跳过确认
    python ros2_ws/scripts/release_arm_torque.py --device leader
"""

import argparse
import json
from pathlib import Path
import sys

WS = Path(__file__).resolve().parent.parent
DEFAULT_CONFIG = WS / "config" / "runtime.json"


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--config", default=str(DEFAULT_CONFIG))
    parser.add_argument("--device", choices=("follower", "leader"), default="follower",
                        help="释放从臂+底盘（默认）或主臂的力矩")
    parser.add_argument("--yes", action="store_true", help="跳过确认直接释放")
    args = parser.parse_args()
    cfg = json.loads(Path(args.config).read_text())
    is_leader = args.device == "leader"
    port = cfg["leader_port"] if is_leader else cfg["robot_port"]

    if not Path(port).exists():
        print(f"串口 {port} 不存在；固定设备名没生效时先运行 install-udev-rules.sh。", file=sys.stderr)
        return 1

    if is_leader:
        from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

        hardware = SO101Leader(SO101LeaderConfig(
            port=port, id=cfg["leader_id"], use_degrees=True,
        ))
    else:
        from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig

        hardware = LeKiwi(LeKiwiConfig(
            port=port,
            id=cfg["robot_id"],
            cameras={},
            use_degrees=True,
            use_base=cfg.get("use_base", True),
        ))
    bus = hardware.bus

    print(f"设备：{port}；电机 {len(bus.motors)} 个：{', '.join(sorted(bus.motors))}")
    print("注意：力矩释放后手臂会因重力下垂，请先用手托住并从行程范围内移开障碍物。", flush=True)
    if not args.yes:
        try:
            answer = input("确认释放力矩？输入 y 继续：").strip().lower()
        except EOFError:
            answer = ""
        if answer not in ("y", "yes"):
            print("已取消，未改动任何寄存器。")
            return 0

    try:
        # A failed servo must not prevent releasing the other powered joints.
        bus.connect(handshake=False)
    except Exception as exc:
        print(f"连不上舵机总线：{exc}\n（舵机要通电才应答；确认 start.sh real 已停止、串口没被占用。）",
              file=sys.stderr)
        return 1
    try:
        released = []
        failures = {}
        for name in bus.motors:
            try:
                # Acknowledged per-motor writes; keep trying the remaining
                # motors even if this one is disconnected or refuses release.
                bus.disable_torque(name, num_retry=5)
            except Exception as exc:
                failures[name] = exc
            else:
                released.append(name)
        if failures:
            print(f"已确认释放 {len(released)}/{len(bus.motors)} 个电机的力矩。")
            print("以下电机的力矩关闭未获确认，请保持支撑并检查接线/供电：", file=sys.stderr)
            for name, exc in failures.items():
                print(f"  {name}: {exc}", file=sys.stderr)
            return 1
        print(f"已释放 {len(bus.motors)} 个电机的力矩（Torque_Enable=0）。现在可以手动掰动手臂。")
    finally:
        # Every selected motor was attempted explicitly. Only close the port;
        # cleanup must not repeat torque writes or obscure partial results.
        bus.disconnect(disable_torque=False)
    return 0


if __name__ == "__main__":
    sys.exit(main())
