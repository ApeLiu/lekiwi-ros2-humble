"""只读诊断（或 --restore 恢复）：标定文件和舵机 EEPROM 里的值，哪个电机哪一项不一致。

host 启动时（lekiwi.py 的 connect）会逐个电机比对两类存储：
  - 标定文件 ~/.cache/huggingface/lerobot/calibration/robots/lekiwi/lekiwi.json
  - 舵机 EEPROM 里的 Min_Position_Limit / Max_Position_Limit / Homing_Offset 寄存器
任何一项不同就报 "Motor calibration does not match the saved LeKiwi file" 并拒绝启动。

默认模式只读、不写任何寄存器、不使能力矩，把两边的值并排打印。
轮子的 homing_offset 已按启动代码的规则豁免（轮子进入速度模式后偏移会漂，属正常）。

--restore 先持久化当前所选舵机的真实 EEPROM 备份，再关闭力矩、解锁并写回标定文件。
写入失败、回读不一致或 Ctrl+C 时尝试回滚原 EEPROM 并复核；结束后保持力矩关闭。
关闭力矩可能使承重关节下落，运行前请支撑好机械臂。
适用场景：文件是最近一次认真标定的结果、舵机里的值来历不明时。写入后立即重读复核。
**前提：恢复前先跑一次默认模式确认文件确实是对的**；舵机换过关节位置就必须重新标定，
不能用本脚本。

用 LeRobot 环境的 Python 运行（conda lekiwi_act）：

    python ros2_ws/scripts/check_calibration.py                      # 只读诊断从臂+底盘
    python ros2_ws/scripts/check_calibration.py --restore             # 从臂：文件 -> 舵机，并复核
    python ros2_ws/scripts/check_calibration.py --device leader       # 只读诊断主臂
    python ros2_ws/scripts/check_calibration.py --device leader --restore
    python ros2_ws/scripts/check_calibration.py --config ros2_ws/config/runtime.json
"""

import argparse
from dataclasses import asdict, replace
from datetime import datetime
import json
import os
from pathlib import Path
import sys

WS = Path(__file__).resolve().parent.parent
DEFAULT_CONFIG = WS / "config" / "runtime.json"
EEPROM_FIELDS = ("homing_offset", "range_min", "range_max")


def comparison_calibration(actual, file_cal, wheels):
    """Apply the startup wheel exemption to a copy, never to the recovery data."""
    result = dict(actual)
    for wheel in wheels:
        if wheel in result and wheel in file_cal:
            result[wheel] = replace(result[wheel], homing_offset=file_cal[wheel].homing_offset)
    return result


def backup_eeprom(cal_path, calibration, port):
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    path = cal_path.with_name(cal_path.name + ".eeprom-before-restore-" + stamp + ".json")
    payload = {
        "port": port,
        "calibration": {name: asdict(value) for name, value in calibration.items()},
    }
    # Exclusive creation preserves earlier snapshots. Flush both data and directory
    # before any torque/lock/calibration mutation can start.
    with path.open("x", encoding="utf-8") as stream:
        json.dump(payload, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    directory = os.open(path.parent, os.O_RDONLY)
    try:
        os.fsync(directory)
    finally:
        os.close(directory)
    return path


def disable_for_eeprom(bus, name):
    # Feetech disable_torque also opens Lock. Never use torque_disabled(),
    # which would automatically re-enable torque when leaving its context.
    bus.disable_torque(name, num_retry=3)
    if (bus.read("Torque_Enable", name, normalize=False, num_retry=3) != 0
            or bus.read("Lock", name, normalize=False, num_retry=3) != 0):
        raise RuntimeError(f"{name}: 未确认力矩关闭和 EEPROM 解锁")


def verify_eeprom(actual, expected):
    problems = []
    for name, saved in expected.items():
        if name not in actual:
            problems.append(f"{name}: 回读缺少电机")
            continue
        for field in EEPROM_FIELDS:
            if getattr(actual[name], field) != getattr(saved, field):
                problems.append(f"{name}: {field} 回读 {getattr(actual[name], field)} / 预期 {getattr(saved, field)}")
    if problems:
        raise RuntimeError("EEPROM 复核失败：" + "; ".join(problems))


def rollback_eeprom(bus, original):
    """Retry recovery, attempting every motor even if another motor is unreachable."""
    for _ in range(3):
        failures = []
        for name, calibration in original.items():
            try:
                disable_for_eeprom(bus, name)
                bus.write_calibration({name: calibration}, cache=False)
            except (Exception, KeyboardInterrupt) as exc:
                failures.append(f"{name}: {type(exc).__name__}: {exc}")
        try:
            verify_eeprom(bus.read_calibration(), original)
        except (Exception, KeyboardInterrupt) as exc:
            failures.append(f"回读: {type(exc).__name__}: {exc}")
        if not failures:
            return []
    return failures


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", default=str(DEFAULT_CONFIG))
    parser.add_argument("--device", choices=("follower", "leader"), default="follower",
                        help="检查从臂+底盘（默认）或主臂")
    parser.add_argument("--restore", action="store_true",
                        help="把标定文件的值写回舵机 EEPROM（写寄存器，不使能力矩），写入后重读复核")
    args = parser.parse_args()
    cfg = json.loads(Path(args.config).read_text())
    is_leader = args.device == "leader"
    port = cfg["leader_port"] if is_leader else cfg["robot_port"]
    if not Path(port).exists():
        print(f"串口 {port} 不存在；固定设备名没生效时先运行 install-udev-rules.sh。")
        return 1

    if is_leader:
        from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

        hardware = SO101Leader(SO101LeaderConfig(
            port=port,
            id=cfg["leader_id"],
            use_degrees=True,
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
    file_cal = dict(bus.calibration)
    cal_path = hardware.calibration_fpath
    print(f"标定文件：{cal_path}")
    if cal_path.exists():
        print(f"最后修改：{datetime.fromtimestamp(cal_path.stat().st_mtime):%Y-%m-%d %H:%M:%S}")
    if not file_cal:
        print("标定文件不存在或没有内容：需要先完整跑一遍 lerobot-calibrate。")
        return 1
    only_file = sorted(set(file_cal) - set(bus.motors))
    if only_file:
        print(f"标定文件里有、当前配置不用的电机：{only_file}（不影响启动判定）")

    print(f"\n打开 {port}，读取 {len(bus.motors)} 个舵机的 EEPROM 寄存器……")
    if args.restore and not set(bus.motors) <= set(file_cal):
        print("标定文件没有覆盖全部电机，不能用于恢复；请先重新标定。")
        return 1
    try:
        bus.connect()
    except (Exception, KeyboardInterrupt) as exc:
        print(f"连不上舵机总线：{exc}\n（舵机要通电才应答；接线/供电问题优先于标定问题。）")
        return 1
    original = None
    mutated = False
    backup_path = None
    try:
        if args.restore:
            raw_before = bus.read_calibration()
            # The recovery snapshot includes exactly the active motors and the
            # real read values, including wheel offsets exempted in diagnostics.
            original = {name: replace(raw_before[name]) for name in bus.motors}
            before = comparison_calibration(original, file_cal, getattr(hardware, "base_motors", {}))
            changed = []
            for name in sorted(bus.motors):
                if name not in file_cal or name not in before:
                    continue
                f, a = file_cal[name], before[name]
                diff = ", ".join(
                    f"{field}(文件 {getattr(f, field)} / 舵机 {getattr(a, field)})"
                    for field in ("homing_offset", "range_min", "range_max")
                    if getattr(f, field) != getattr(a, field)
                )
                if diff:
                    changed.append(f"  {name}: {diff}")
            if changed:
                print("写入前不一致（以下值将被标定文件覆盖）：")
                print("\n".join(changed))
            else:
                print("写入前两边已一致；仍按要求重写一次 EEPROM。")
            backup_path = backup_eeprom(cal_path, original, port)
            print(f"原 EEPROM 备份：{backup_path}")
            print("正在把标定文件的值写入舵机 EEPROM（Homing_Offset + 量程上/下限）……")
            # Set before the call: torque/lock writes themselves may fail partway.
            mutated = True
            for name in bus.motors:
                disable_for_eeprom(bus, name)
            target = {name: file_cal[name] for name in bus.motors}
            bus.write_calibration(target, cache=False)
            actual = bus.read_calibration()
            # Verify every written register, including wheel offsets: the startup
            # comparison exemption must not hide a failed restore write.
            verify_eeprom(actual, target)
            print("写入完成，已重读舵机复核；力矩保持关闭。")
        else:
            actual = bus.read_calibration()
    except (Exception, KeyboardInterrupt) as exc:
        print(f"{'写入' if args.restore else '读取'}寄存器失败：{type(exc).__name__}: {exc}")
        if mutated:
            failures = rollback_eeprom(bus, original)
            if failures:
                print("回滚失败；状态可能不一致，请停止启动 host，保留备份并人工检查：")
                for failure in failures:
                    print("  " + failure)
                print("已尝试关闭所有所选舵机的力矩；通信失败的电机无法确认力矩状态。")
            else:
                print("已回滚原 EEPROM 并重读复核；所有所选舵机力矩保持关闭。")
            print(f"原 EEPROM 备份：{backup_path}")
        elif args.restore:
            print("尚未修改设备寄存器；请检查 EEPROM 读取和备份是否成功。")
        return 1
    finally:
        bus.disconnect(disable_torque=False)

    # 和 lekiwi.py 的 is_calibrated 相同的豁免：轮子进入速度模式后 homing_offset 会漂。
    actual = comparison_calibration(actual, file_cal, getattr(hardware, "base_motors", {}))

    print(f"\n{'电机':<18}{'ID':>3}   {'homing_offset':>22}   {'range_min':>22}   {'range_max':>22}   判定")
    problems = []
    for name in sorted(bus.motors):
        if name not in file_cal:
            problems.append(f"{name}: 标定文件里缺这个电机，需要重新标定")
            continue
        f, a = file_cal[name], actual[name]
        same = bus._same_calibration(name, a)
        row = [f"{name:<18}{f.id:>3}"]
        for field in ("homing_offset", "range_min", "range_max"):
            row.append(f"{field:>10} {getattr(f, field):>5} → {getattr(a, field):<5}".rjust(22))
        row.append("一致" if same else "不一致")
        print("   ".join(row))
        if not same:
            diff = ", ".join(
                f"{field}(文件 {getattr(f, field)} / 舵机 {getattr(a, field)})"
                for field in ("homing_offset", "range_min", "range_max")
                if getattr(f, field) != getattr(a, field)
            )
            problems.append(f"{name}: {diff}")
    for motor in sorted(set(bus.motors) - set(file_cal)):
        problems.append(f"{motor}: 标定文件里缺这个电机")

    print("\n===== 结论 =====")
    if not problems:
        if args.restore:
            next_step = "重新调用 /lekiwi/start_follow。" if is_leader else "重新运行 bash ros2_ws/scripts/start.sh real。"
            print(f"恢复完成，文件和舵机已一致。现在可以{next_step}")
        else:
            print("文件和舵机完全一致，可以直接启动。")
        return 0
    if args.restore:
        print("恢复后仍有不一致（写入可能没有生效），请把本输出发给维护者，不要反复重试。")
        for line in problems:
            print("  " + line)
        return 1
    for line in problems:
        print("  " + line)
    print(
        "\n两边以谁为准需要人来定：\n"
        "  - 以文件为准（重新标定）：conda activate lekiwi_act 后按 README“接真实硬件”一节\n"
        "    跑 lerobot-calibrate，它会同时更新文件和舵机。\n"
        "  - 以舵机为准（改文件）：手动编辑 json 后再试启动，改动前先备份。\n"
        "改任何一边之前，先把本输出发给维护者确认。"
    )
    return 1


if __name__ == "__main__":
    sys.exit(main())
