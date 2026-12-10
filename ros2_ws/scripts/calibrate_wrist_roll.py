"""Measure only the assembled LeKiwi follower's wrist roll with its torque off."""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time

from lerobot.motors import MotorCalibration
from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig
from lerobot.utils import utils


def measure_wrist(bus, wrist, drive_mode):
    motor = bus.motors[wrist]
    resolution = bus.resolution(motor.model)
    expected_center = (resolution - 1) // 2
    bus.disable_torque(wrist)
    bus.set_operating_mode("position", wrist)
    input("支撑好从臂，把腕滚转放到实际可用行程的中间，手扶稳后按回车。")
    offset = bus.set_half_turn_homings([wrist])[wrist]
    center = bus.read("Present_Position", wrist, normalize=False, num_retry=5)
    if abs(center - expected_center) > 10:
        raise ValueError(f"腕部居中后读到 {center}，预期接近 {expected_center}。请保持中位不动后重试。")

    print(f"中位读数 {center}。轻转到两侧安全边界，再返回中位，稳定后按回车保存。")
    print("给机械限位和腕相机线留余量。按 Ctrl+C 可取消本次测量。")
    minimum = maximum = previous = center
    while True:
        position = bus.read("Present_Position", wrist, normalize=False, num_retry=5)
        if not 0 < position < resolution - 1 or abs(position - previous) > resolution / 2:
            raise ValueError(f"腕部读数可能跨界（{previous} → {position}）。本次记录作废，请回中位重测。")
        minimum, maximum = min(minimum, position), max(maximum, position)
        previous = position
        print(f"\rMIN={minimum:4d}  POS={position:4d}  MAX={maximum:4d}", end="", flush=True)
        if utils.enter_pressed():
            print()
            if minimum < center < maximum and abs(position - center) <= (maximum - minimum) / 4:
                return MotorCalibration(motor.id, drive_mode, offset, minimum, maximum)
            print("请扫过中位两侧，并回到中位附近后再按回车。")
        time.sleep(0.02)


def main():
    config_path = Path(__file__).resolve().parents[1] / "config" / "runtime.json"
    config = json.loads(config_path.read_text())
    robot = LeKiwi(LeKiwiConfig(port=config["robot_port"], id=config["robot_id"], cameras={}))
    bus = robot.bus
    wrist = "arm_wrist_roll"
    if set(robot.calibration) != set(bus.motors):
        raise ValueError("This command requires an existing LeKiwi calibration for all nine motors.")

    bus.connect()
    try:
        previous = bus.read_calibration()[wrist]
        try:
            measured = {wrist: measure_wrist(bus, wrist, robot.calibration[wrist].drive_mode)}
            minimum, maximum, _ = robot._wrist_roll_range(measured)
            bus.write_calibration(measured, cache=False)
            robot.calibration.update(measured)
            with TemporaryDirectory(dir=robot.calibration_fpath.parent) as directory:
                staged = Path(directory) / robot.calibration_fpath.name
                robot._save_calibration(staged)
                # Keep the old file intact until the joint and its new file are ready.
                staged.replace(robot.calibration_fpath)
        except (Exception, KeyboardInterrupt):
            bus.write_calibration({wrist: previous}, cache=False)
            raise
        angle = (maximum - minimum) * 360 / (bus.resolution(bus.motors[wrist].model) - 1)
        print(f"ID 5 已保存实测安全范围 {minimum}–{maximum}（约 {angle:.0f}°）到 {robot.calibration_fpath}")
    finally:
        bus.disconnect(disable_torque=False)


if __name__ == "__main__":
    main()
