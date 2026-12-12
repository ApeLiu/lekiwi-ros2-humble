"""把从臂 ID1（shoulder_pan）重新定零为与主臂一致，并放开整圈量程。

背景：当前从臂 shoulder_pan 的标定量程只有约 ±119.5°，而主机装配零位相差约
90°。仅用 follow_joint_offsets_degrees=-90 做软件补偿时，主臂往负方向转会把从臂
目标推到 -170° 左右，超过从臂位置限制；host 还会打印
"Relative goal position magnitude had to be clamped to be safe"。

本脚本只处理从臂 arm_shoulder_pan 一个舵机：
  1. 让用户在两臂肩摆物理对齐、主臂肩摆处于标定中位（约 0°）时按回车；
  2. 把该姿态的 Present_Position 重新映射为新的 0°（raw ≈ 2048）；
  3. 将该关节的 Min/Max_Position_Limit 改为 0/4095，允许 ±180°；
  4. 同步写 EEPROM 和标定文件，并把当前位置写成 Goal_Position，避免下次上电跳变；
  5. 成功后移除 runtime.json 里的肩摆软件补偿，并把 host 钳位提高到 180°。

默认只做只读预览。确认物理姿态对齐后才加 --apply 真正写寄存器和文件。
运行前必须停止 start.sh real 和所有 follow/record/policy 任务。

    conda activate lekiwi_act
    python ros2_ws/scripts/recenter_shoulder_pan.py                 # 预览
    python ros2_ws/scripts/recenter_shoulder_pan.py --apply          # 实际写入
"""

import argparse
from dataclasses import asdict, replace
from datetime import datetime
import json
from pathlib import Path
import shutil
import sys

WS = Path(__file__).resolve().parent.parent
DEFAULT_CONFIG = WS / "config" / "runtime.json"
MOTOR = "arm_shoulder_pan"
LEADER_JOINT = "shoulder_pan"
TARGET_RAW = 2048
FULL_MIN = 0
FULL_MAX = 4095
MAX_OFFSET = 2047
ENCODER = 4096


def circular_delta(start: int, end: int) -> int:
    """12 位编码器上从 start 到 end 的最短带符号差值。"""
    return ((int(end) - int(start) + ENCODER // 2) % ENCODER) - ENCODER // 2


def signed_offset(value: float) -> int:
    """Feetech 12 位 sign-magnitude Homing_Offset 的合法值。"""
    value = int(round(value))
    wrapped = ((value + ENCODER // 2) % ENCODER) - ENCODER // 2
    return max(-MAX_OFFSET, min(MAX_OFFSET, wrapped))


def proposed_offset(old_offset: int, present_raw: int, sign: int) -> int:
    """把 present_raw 映射到 TARGET_RAW 所需的新 Homing_Offset。"""
    return signed_offset(old_offset + sign * circular_delta(present_raw, TARGET_RAW))


def backup(path: Path, stamp: str) -> Path:
    target = path.with_name(path.name + ".before-recenter-" + stamp)
    shutil.copy2(path, target)
    return target


def same_eeprom(actual, expected) -> bool:
    return all(getattr(actual, field) == getattr(expected, field)
               for field in ("homing_offset", "range_min", "range_max"))


def disable_for_eeprom(bus) -> None:
    # SerialMotorsBus.disable_torque also opens the Feetech EEPROM lock.
    # Do not use torque_disabled(): it would re-enable torque on exit.
    bus.disable_torque(MOTOR, num_retry=3)
    if bus.read("Torque_Enable", MOTOR, normalize=False) != 0 or bus.read("Lock", MOTOR, normalize=False) != 0:
        raise RuntimeError("未确认力矩关闭且 EEPROM 已解锁，停止写入。")


def write_goal(bus, goal: int) -> None:
    bus.write("Goal_Position", MOTOR, goal, normalize=False, num_retry=3)
    if bus.read("Goal_Position", MOTOR, normalize=False, num_retry=3) != goal:
        raise RuntimeError("Goal_Position 复核失败。")


def rollback(bus, robot, config_path: Path, snapshot: dict) -> list[str]:
    """Attempt all independent restores, and report every failed component."""
    failures = []
    try:
        disable_for_eeprom(bus)
        bus.write_calibration({MOTOR: snapshot["eeprom"]}, cache=False)
        if not same_eeprom(bus.read_calibration()[MOTOR], snapshot["eeprom"]):
            raise RuntimeError("EEPROM 回读不一致")
        write_goal(bus, snapshot["goal"])
    except (Exception, KeyboardInterrupt) as exc:
        failures.append(f"EEPROM/Goal_Position: {type(exc).__name__}: {exc}")
    for path, data in ((robot.calibration_fpath, snapshot["cal_bytes"]), (config_path, snapshot["cfg_bytes"])):
        try:
            path.write_bytes(data)
        except (Exception, KeyboardInterrupt) as exc:
            failures.append(f"{path}: {type(exc).__name__}: {exc}")
    robot.calibration = snapshot["robot_cache"]
    bus.calibration = snapshot["bus_cache"]
    return failures


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", default=str(DEFAULT_CONFIG))
    parser.add_argument("--apply", action="store_true", help="实际写 EEPROM、标定文件和 runtime.json")
    args = parser.parse_args()
    config_path = Path(args.config).resolve()
    cfg = json.loads(config_path.read_text())

    from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig
    from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

    robot = LeKiwi(LeKiwiConfig(
        port=cfg["robot_port"], id=cfg["robot_id"], cameras={},
        use_degrees=True, use_base=cfg.get("use_base", True),
    ))
    leader = SO101Leader(SO101LeaderConfig(
        port=cfg["leader_port"], id=cfg["leader_id"], use_degrees=True,
    ))
    bus = robot.bus
    old = robot.calibration.get(MOTOR)
    if old is None:
        print(f"标定文件缺少 {MOTOR}，请先完整标定。")
        return 1
    sign = bus._definition(MOTOR).homing_offset_sign
    if sign not in (-1, 1):
        print(f"{MOTOR} 没有可用的 Homing_Offset 符号定义，无法安全重定零。")
        return 1

    snapshot = None
    mutated = False
    try:
        bus.connect()
        # Hardware.connect() configures registers, even with calibrate=False.
        # Raw bus connections only handshake/read and do not alter torque.
        leader.bus.connect()
        actual_old = bus.read_calibration()[MOTOR]
        if args.apply:
            snapshot = {
                "eeprom": actual_old,
                "goal": int(bus.read("Goal_Position", MOTOR, normalize=False)),
                "torque": int(bus.read("Torque_Enable", MOTOR, normalize=False)),
                "lock": int(bus.read("Lock", MOTOR, normalize=False)),
                "cal_bytes": robot.calibration_fpath.read_bytes(),
                "cfg_bytes": config_path.read_bytes(),
                "robot_cache": dict(robot.calibration),
                "bus_cache": dict(bus.calibration),
            }
            stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
            cal_backup = backup(robot.calibration_fpath, stamp)
            cfg_backup = backup(config_path, stamp)
            eeprom_backup = robot.calibration_fpath.with_name(
                robot.calibration_fpath.name + ".eeprom-before-recenter-" + stamp + ".json"
            )
            eeprom_backup.write_text(json.dumps({
                "calibration": {MOTOR: asdict(actual_old)},
                "goal_position": snapshot["goal"], "torque_enable": snapshot["torque"], "lock": snapshot["lock"],
            }, ensure_ascii=False, indent=2) + "\n")
            # Set before the call: torque/lock writes may fail halfway through.
            mutated = True
            disable_for_eeprom(bus)
        mode = "从臂肩摆力矩已关闭，可以手掰；结束后保持关闭。" if args.apply else (
            "只读预览不会关闭力矩；请自行确认关节可自由移动，勿强掰带力矩的关节。"
        )
        input(
            "\n请把【主臂肩摆】摆到标定中位（接近 0°），并手动把【从臂肩摆】"
            "摆到与主臂相同的物理朝向。\n"
            + mode + "确认对齐后按回车；Ctrl+C 取消： "
        )
        present_raw = int(bus.sync_read("Present_Position", [MOTOR], normalize=False)[MOTOR])
        leader_angle = float(leader.bus.sync_read("Present_Position", [LEADER_JOINT])[LEADER_JOINT])
        new_offset = proposed_offset(actual_old.homing_offset, present_raw, sign)
        old_degrees = (present_raw - (old.range_min + old.range_max) / 2) * 360 / FULL_MAX
        print(f"\n主臂肩摆当前角度：{leader_angle:+.2f}°（请确认接近中位）")
        print(f"从臂当前 raw={present_raw}，旧标定下约 {old_degrees:+.2f}°")
        print("拟写入的 shoulder_pan 标定：")
        print(f"  homing_offset: EEPROM {actual_old.homing_offset} / 文件 {old.homing_offset} -> {new_offset}")
        print(f"  range_min:     {old.range_min} -> {FULL_MIN}")
        print(f"  range_max:     {old.range_max} -> {FULL_MAX}")
        print(f"  新零位对应 raw≈{TARGET_RAW}，可用范围约 ±180°")
        if abs(leader_angle) > 5.0:
            raise RuntimeError(f"主臂肩摆 {leader_angle:+.2f}° 离中位太远；请重新摆到接近 0° 再运行。")
        if not args.apply:
            print("\n这是预览，未写任何寄存器或文件。确认无误后加 --apply 重新运行。")
            return 0

        new_cal = replace(old, homing_offset=new_offset, range_min=FULL_MIN, range_max=FULL_MAX)
        written_offset = new_offset
        for _ in range(3):
            bus.write_calibration({MOTOR: new_cal}, cache=False)
            after_raw = int(bus.sync_read("Present_Position", [MOTOR], normalize=False)[MOTOR])
            error = circular_delta(after_raw, TARGET_RAW)
            if abs(error) <= 2:
                break
            written_offset = signed_offset(written_offset + sign * error)
            new_cal = replace(new_cal, homing_offset=written_offset)
        else:
            raise RuntimeError(f"重定零后 raw={after_raw}，离目标 {TARGET_RAW} 太远。")

        write_goal(bus, after_raw)
        actual = bus.read_calibration()[MOTOR]
        if not same_eeprom(actual, new_cal):
            raise RuntimeError("EEPROM 复核失败。")

        updated = dict(robot.calibration)
        updated[MOTOR] = new_cal
        robot.calibration = updated
        robot._save_calibration()

        cfg["max_relative_target_degrees"] = 180.0
        offsets = dict(cfg.get("follow_joint_offsets_degrees", {}))
        offsets.pop(MOTOR + ".pos", None)
        cfg["follow_joint_offsets_degrees"] = offsets
        config_path.write_text(json.dumps(cfg, ensure_ascii=False, indent=2) + "\n")
        bus.calibration = dict(bus.calibration) | {MOTOR: new_cal}

        print("\n完成：")
        print(f"  EEPROM 复核通过，重定零后 raw={after_raw}")
        print(f"  标定文件：{robot.calibration_fpath}（备份 {cal_backup}）")
        print(f"  运行配置：{config_path}（备份 {cfg_backup}）")
        print(f"  原 EEPROM/Goal_Position/力矩状态：{eeprom_backup}")
        print("  已移除 shoulder_pan 的 -90° 软件补偿，host 钳位设为 180°")
        print("  从臂肩摆力矩保持关闭；本脚本不会自动重新使能。")
        print("现在可以重新启动 start.sh real，再重新调用 /lekiwi/start_follow。")
        return 0
    except (Exception, KeyboardInterrupt) as exc:
        print("\n已取消。" if isinstance(exc, KeyboardInterrupt) else f"失败：{exc}")
        if mutated:
            failures = rollback(bus, robot, config_path, snapshot)
            if failures:
                print("回滚失败；状态可能不一致，请停止启动 host，保留备份并人工检查：")
                for failure in failures:
                    print("  " + failure)
            else:
                print("已回滚原 EEPROM、Goal_Position、标定文件和运行配置；肩摆力矩保持关闭。")
        else:
            print("未写任何设备寄存器或原始配置文件。")
        return 1
    finally:
        try:
            bus.disconnect(disable_torque=False)
        except Exception:
            pass
        try:
            leader.bus.disconnect(disable_torque=False)
        except Exception:
            pass


if __name__ == "__main__":
    sys.exit(main())
