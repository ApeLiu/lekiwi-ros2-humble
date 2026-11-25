"""两路相机的帧率诊断：单独出图、同时出图、光线测试。

主控按 30 帧/秒取画面。2026-11-25 实测前视相机对着桌面时只有 7.7~17 帧/秒，
对着天花板灯的腕部相机是 30 帧/秒。

帧率不够有三种原因，处理方法完全不同：

1. 光线不足：这类相机没有曝光时间控制（读数是 -1），由相机内部自动决定。
   画面暗时相机会放慢出图。加光后恢复。
2. 传输带宽不够：未压缩的 640×480 画面每路每秒约 18 MB，相机经过集线器或线材不好时会丢帧。
   分辨率降到 320×240（数据量是原来的四分之一）后恢复。
3. 相机或驱动本身达不到 30 帧：加光、降低分辨率都没用。

阶段 1、2 用 LeRobot 的相机类，配置取自 runtime.json，和主控启动时完全一致。
阶段 3 需要配合：轮到某个相机时，用手机手电筒对着它的镜头照，再回到终端按回车。

用 LeRobot 环境的 Python 运行（conda lekiwi_act），在仓库根目录执行，约 2 分钟：

    python ros2_ws/scripts/check_cameras.py
    python ros2_ws/scripts/check_cameras.py --seconds 15
"""

import argparse
import json
import sys
import threading
import time
from pathlib import Path

WS = Path(__file__).resolve().parents[1]
FULL = (640, 480)
SMALL = (320, 240)


def summarize(stamps, skip=0.0):
    """帧到达时刻（秒）-> (帧/秒, 95% 的帧间隔, 最大帧间隔)。开头的 skip 秒不参与统计。"""
    if stamps:
        start = stamps[0] + skip
        stamps = [s for s in stamps if s >= start]
    if len(stamps) < 2:
        return 0.0, float("inf"), float("inf")
    gaps = sorted(b - a for a, b in zip(stamps, stamps[1:]))
    return (len(stamps) - 1) / (stamps[-1] - stamps[0]), gaps[int(len(gaps) * 0.95)], gaps[-1]


def report(stamps, skip=0.0):
    fps, p95, worst = summarize(stamps, skip)
    if stamps:
        print(f"{fps:.1f} 帧/秒，95% 的帧间隔 {p95 * 1000:.0f} 毫秒，最大 {worst * 1000:.0f} 毫秒")
    else:
        print("没有取到画面")
    return fps


def measure(getters, seconds):
    """每隔 2 毫秒查看一次每个相机有没有新帧，记录新帧到达的时刻。"""
    stamps = {name: [] for name in getters}
    seen = dict.fromkeys(getters)
    started = time.perf_counter()
    try:
        while time.perf_counter() - started < seconds:
            for name, get in getters.items():
                now = time.perf_counter()
                stamp = get()
                if stamp is not None and stamp != seen[name]:
                    seen[name] = stamp
                    stamps[name].append(now)
            time.sleep(0.002)
    except KeyboardInterrupt:
        pass
    return stamps


def latest_stamp(cam):
    with cam.frame_lock:
        return cam.latest_timestamp


def brightness(frame):
    import cv2

    return cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY).mean()


def save_frame(frame, path):
    from PIL import Image

    Image.fromarray(frame).save(path)
    print(f"    画面已存到 {path}")


def usb_position(path):
    """相机在 USB 上的位置：3-5 是直插笔记本的口，3-8.1 是经过集线器后的口。"""
    try:
        link = Path("/sys/class/video4linux") / Path(path).name / "device"
        if not link.exists():
            return "?"
        return Path(link.resolve()).parent.name
    except OSError:
        return "?"


class Grabber(threading.Thread):
    """在后台连续取画面，只记录每一帧到达的时刻，不解码。"""

    def __init__(self, cap):
        super().__init__(daemon=True)
        self.cap, self.stamps, self.failures = cap, [], 0
        self.stop_event = threading.Event()

    def run(self):
        while not self.stop_event.is_set():
            if self.cap.grab():
                self.stamps.append(time.perf_counter())
            else:
                self.failures += 1
                time.sleep(0.01)

    def finish(self):
        self.stop_event.set()
        self.join(timeout=3)


def open_raw(path, size):
    import cv2

    cap = cv2.VideoCapture(path, cv2.CAP_V4L2)
    if not cap.isOpened():
        cap.release()
        return None
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(size[0]))
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(size[1]))
    cap.set(cv2.CAP_PROP_FPS, 30.0)
    return cap


def raw_session(path, size, seconds):
    """打开相机取 seconds 秒画面 -> (帧/秒, 画面平均亮度, 一帧画面)。开头 1 秒不计入。"""
    cap = open_raw(path, size)
    if cap is None:
        return None
    grabber = Grabber(cap)
    try:
        grabber.start()
        time.sleep(seconds + 1.0)
        grabber.finish()
        fps = summarize(grabber.stamps, skip=1.0)[0]
        frame = luma = None
        if cap.grab():
            ok, frame = cap.retrieve()
            if ok:
                luma = brightness(frame)
            else:
                frame = None
        if grabber.failures:
            print(f"    （取画面失败 {grabber.failures} 次）")
        return fps, luma, frame
    finally:
        grabber.finish()
        cap.release()


def light_test(name, path, seconds, out_dir):
    """单独测一个相机：原画面、降到 320×240、加光后。返回 (原画面, 320×240, 加光后) 的帧/秒。"""
    where = usb_position(path)
    print(f"\n--- {name} 相机（{path}，USB 位置 {where}，{'经过集线器或拓展坞' if '.' in where else '直插笔记本'}）---")
    results = {}
    for label, size, seconds_here, key in (
        ("原来的画面 640×480", FULL, seconds, "before"),
        (f"降低分辨率 {SMALL[0]}×{SMALL[1]}", SMALL, 4.0, "small"),
    ):
        session = raw_session(path, size, seconds_here)
        if session is None:
            print(f"    {label}：相机打不开")
            return results
        fps, luma, frame = session
        results[key] = fps
        print(f"    {label}：{fps:.1f} 帧/秒" + (f"，画面平均亮度 {luma:.0f}/255" if luma is not None else ""))
        if key == "before" and frame is not None:
            save_frame(frame, out_dir / f"{name}_light_before.png")
    try:
        input(f"    现在用手机手电筒对着 {name} 相机的镜头照，照好后按回车开始测量（保持照着约 {seconds:g} 秒）...")
    except (EOFError, KeyboardInterrupt):
        print("\n    已跳过加光测试。")
        return results
    session = raw_session(path, FULL, seconds)
    if session is None:
        print("    加光后：相机打不开")
        return results
    fps, luma, frame = session
    results["light"] = fps
    print(f"    加光后 640×480：{fps:.1f} 帧/秒" + (f"，画面平均亮度 {luma:.0f}/255" if luma is not None else ""))
    if frame is not None:
        save_frame(frame, out_dir / f"{name}_light_after.png")
    return results


def judge(results, good_fps):
    """一个相机的光线测试结果 -> 结论。"""
    before, small, light = (results.get(k, 0.0) for k in ("before", "small", "light"))
    if before >= good_fps:
        return "单独出图本来就正常"
    if light >= good_fps:
        return "加光后恢复：光线不足时相机会自己放慢"
    if small >= good_fps:
        return "加光没用、降低分辨率后恢复：USB 传输的数据量太大"
    if "light" in results:
        return "加光和降低分辨率都没恢复：相机或驱动本身达不到目标帧率"
    return "加光测试被跳过，无法判断"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", default=str(WS / "config" / "runtime.json"))
    parser.add_argument("--seconds", type=float, default=6.0, help="每个阶段取画面的时长")
    args = parser.parse_args()
    seconds = args.seconds

    sys.path.insert(0, str(WS / "runtime"))
    import start_host  # noqa: E402  与主控共用同一份相机配置

    cfg = json.loads(Path(args.config).read_text())
    expected_fps = cfg["fps"]
    good_fps = 0.9 * expected_fps
    configs = start_host.camera_configs(cfg)
    for name, config in configs.items():
        if isinstance(config.index_or_path, str) and not Path(config.index_or_path).exists():
            print(f"[{name}] 设备不存在：{config.index_or_path}")
            return 1

    out_dir = Path.cwd() / "outputs" / "camera_check"
    out_dir.mkdir(parents=True, exist_ok=True)
    names = list(configs)
    results = {}  # (阶段, 相机) -> 帧/秒

    from lerobot.cameras.opencv import OpenCVCamera

    def connect(config):
        cam = OpenCVCamera(config)
        started = time.perf_counter()
        cam.connect(warmup=True)
        return cam, time.perf_counter() - started

    print(f"===== 阶段 1：每个相机单独出图，各取 {seconds:g} 秒 =====")
    for name, config in configs.items():
        cam, took = connect(config)
        try:
            stamps = measure({name: lambda: latest_stamp(cam)}, seconds)[name]
            print(f"（{name}，{config.index_or_path}，连接用时 {took:.1f} 秒）")
            print("    ", end="")
            results[("单独", name)] = report(stamps)
        finally:
            cam.disconnect()

    print(f"\n===== 阶段 2：两个相机同时出图（主控的实际工作方式），取 {seconds:g} 秒 =====")
    cams = {name: connect(config)[0] for name, config in configs.items()}
    try:
        stamps = measure({name: (lambda c=cam: latest_stamp(c)) for name, cam in cams.items()}, seconds)
        for name in names:
            print(f"[{name}]", end=" ")
            results[("同时", name)] = report(stamps[name])
        for name, cam in cams.items():
            with cam.frame_lock:
                frame = cam.latest_frame.copy()
            print(f"  [{name}] 画面平均亮度 {brightness(frame):.0f}/255")
            save_frame(frame, out_dir / f"{name}.png")
    finally:
        for cam in cams.values():
            cam.disconnect()

    print("\n===== 阶段 3：光线测试（每个相机单独出图）=====")
    print("这一步需要你配合：轮到哪个相机，就用手机手电筒对着它的镜头照。")
    print("分不清手里哪个是哪个，可以打开 outputs/camera_check/ 里刚存的画面来对照。")
    light_results = {}
    try:
        for name, config in configs.items():
            light_results[name] = light_test(name, config.index_or_path, seconds, out_dir)
    except KeyboardInterrupt:
        print("\n阶段 3 被中断。")

    print("\n===== 结论 =====")
    both_ok = all(results.get(("同时", name), 0.0) >= good_fps for name in names)
    if both_ok:
        print(f"两个相机同时出图正常，都是 {expected_fps} 帧/秒。")
        return 0
    for name in names:
        print(f"[{name}] {judge(light_results.get(name, {}), good_fps)}")
    print("把上面的完整输出发回来。")
    return 1


if __name__ == "__main__":
    sys.exit(main())
