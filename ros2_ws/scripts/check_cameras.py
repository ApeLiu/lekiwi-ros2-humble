"""两路相机的帧率诊断：单独出图、同时出图、光线测试。

主控按 30 帧/秒取画面。2026-11-25 实测：前视相机对着深色键盘、桌面这类暗的画面时只有 8~20 帧/秒，
帧间隔很整齐（约 68 或 133 毫秒）；对着天花板灯时是 30 帧/秒。这类相机没有曝光时间控制
（读数是 -1），画面暗时由相机内部自动放慢出图，软件里改不了，只能改善照明。

两件容易误判的事：
- 画面平均亮度说明不了帧率快慢。亮度是相机自动调过的，对着黑键盘也能调到 150 左右。
- 测试期间不要挪动相机。各阶段之间画面变了，结果就没法互相比较。

帧率不够有三种原因，处理方法完全不同：

1. 光线不足：这类相机没有曝光时间控制（读数是 -1），由相机内部自动决定。
   画面暗时相机会放慢出图。加光后恢复。
2. 传输带宽不够：未压缩的 640×480 画面每路每秒约 18 MB，相机经过集线器或线材不好时会丢帧。
   分辨率降到 320×240（数据量是原来的四分之一）后恢复。
3. 相机或驱动本身达不到 30 帧：加光、降低分辨率都没用。

阶段 1、2 用 LeRobot 的相机类，配置取自 runtime.json，和主控启动时完全一致。
阶段 3 只在阶段 2 有相机偏慢时进行：两个相机保持同时出图，轮到哪个相机就用手机手电筒对着它的
镜头照，再回到终端按回车。

用 LeRobot 环境的 Python 运行（conda lekiwi_act），在仓库根目录执行，约 2 分钟：

    python ros2_ws/scripts/check_cameras.py
    python ros2_ws/scripts/check_cameras.py --seconds 15
"""

import argparse
import json
import os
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
        link = Path("/sys/class/video4linux") / os.path.realpath(path).rsplit("/", 1)[-1] / "device"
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


def pair_session(paths, sizes, seconds):
    """两个相机同时打开各取 seconds 秒 -> {相机: 帧/秒}。开头 1 秒不计入。sizes 是 {相机: (宽, 高)}。"""
    caps = {name: open_raw(path, sizes[name]) for name, path in paths.items()}
    grabbers = {}
    try:
        for name, cap in caps.items():
            if cap is not None:
                grabbers[name] = Grabber(cap)
                grabbers[name].start()
        time.sleep(seconds + 1.0)
        return {name: summarize(grabber.stamps, skip=1.0)[0] for name, grabber in grabbers.items()}
    finally:
        for grabber in grabbers.values():
            grabber.finish()
        for cap in caps.values():
            if cap is not None:
                cap.release()


def light_test(name, paths, seconds, good_fps):
    """两个相机保持同时出图，测 name 这个相机：原画面、降到 320×240、加光后。返回各项的帧/秒。"""
    results = {}
    sizes = dict.fromkeys(paths, FULL)
    for label, key, size, take in (
        ("原来的画面 640×480", "before", FULL, seconds),
        (f"降低分辨率 {SMALL[0]}×{SMALL[1]}", "small", SMALL, 4.0),
    ):
        sizes[name] = size
        session = pair_session(paths, sizes, take)
        results[key] = session.get(name, 0.0)
        others = "，".join(f"{other} {fps:.1f}" for other, fps in session.items() if other != name)
        print(f"    {label}：{results[key]:.1f} 帧/秒" + (f"（另一个相机 {others}）" if others else ""))
    if results["before"] >= good_fps:
        print("    这次它没慢下来，不做加光测试。相机不动再跑一次。")
        return results
    try:
        input(f"    现在用手机手电筒对着 {name} 相机的镜头照，照好后按回车开始测量（保持照着约 {seconds:g} 秒）...")
    except (EOFError, KeyboardInterrupt):
        print("\n    已跳过加光测试。")
        return results
    session = pair_session(paths, dict.fromkeys(paths, FULL), seconds)
    results["light"] = session.get(name, 0.0)
    print(f"    加光后 640×480：{results['light']:.1f} 帧/秒")
    return results


def judge(results, good_fps):
    """一个相机的光线测试结果 -> 结论。"""
    before, small, light = (results.get(k, 0.0) for k in ("before", "small", "light"))
    if before >= good_fps:
        return "这次没慢下来，没做加光测试"
    if light >= good_fps:
        return "加光后恢复：画面太暗，相机自己放慢了。给它拍的地方加灯"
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
            print(f"（{name}，{config.index_or_path}，连接用时 {took:.1f} 秒）")
            print("    刚连上后：", end="")
            results[("单独", name)] = report(measure({name: lambda: latest_stamp(cam)}, seconds)[name])
            # 刚连上后的头几秒偏慢时，紧接着再取一次，看是相机还没稳定，还是一直慢。
            if results[("单独", name)] < good_fps:
                print("    紧接着再取一次：", end="")
                again = report(measure({name: lambda: latest_stamp(cam)}, seconds)[name])
                results[("单独再测", name)] = again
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
            print(f"  [{name}] 画面平均亮度 {brightness(frame):.0f}/255（相机自动调过的，不代表光线够不够）")
            save_frame(frame, out_dir / f"{name}.png")
    finally:
        for cam in cams.values():
            cam.disconnect()

    slow = [name for name in names if results.get(("同时", name), 0.0) < good_fps]
    light_results = {}
    if slow:
        print("\n===== 阶段 3：光线测试（两个相机保持同时出图）=====")
        print("这一步需要你配合：轮到哪个相机，就用手机手电筒对着它的镜头照。测试期间不要挪动相机。")
        print("分不清手里哪个是哪个，可以打开 outputs/camera_check/ 里刚存的画面来对照。")
        paths = {name: config.index_or_path for name, config in configs.items()}
        try:
            for name in slow:
                print(f"\n--- {name} 相机（{paths[name]}，USB 位置 {usb_position(paths[name])}）---")
                light_results[name] = light_test(name, paths, seconds, good_fps)
        except KeyboardInterrupt:
            print("\n阶段 3 被中断。")

    print("\n===== 结论 =====")
    both_ok = all(results.get(("同时", name), 0.0) >= good_fps for name in names)
    if both_ok:
        print(f"两个相机同时出图正常，都是 {expected_fps} 帧/秒。")
        for name in names:
            if results.get(("单独", name), 0.0) < good_fps:
                again = results.get(("单独再测", name), 0.0)
                if again >= good_fps:
                    print(f"[{name}] 单独出图刚连上后偏慢，紧接着再测已恢复 {again:.1f} 帧/秒："
                          "只是刚连上后的头几秒，和主控的工作方式无关。")
                else:
                    print(f"[{name}] 单独出图偏慢，紧接着再测只有 {again:.1f} 帧/秒，见上面的光线测试。")
        return 0
    for name in slow:
        print(f"[{name}] {judge(light_results.get(name, {}), good_fps)}")
    print("把上面的完整输出发回来。")
    return 1


if __name__ == "__main__":
    sys.exit(main())
