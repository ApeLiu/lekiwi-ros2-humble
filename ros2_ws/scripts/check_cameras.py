"""两路相机的帧率诊断：单独出图、同时出图、固定曝光后出图。

主控按 30 帧/秒取画面。2026-11-25 实测两个相机同时出图时 front 16.8、wrist 24.1 帧/秒。
帧率不够有三种原因，处理方法完全不同：

1. 抢带宽：两个相机走同一个 USB 控制器。单独出图正常，同时出图才变慢。
2. 自动曝光：光线不足时相机把曝光时间拉长，单独出图也慢；固定成短曝光后恢复。
3. 相机或驱动本身达不到 30 帧：单独出图慢，固定曝光后也慢。

阶段 1、2 用 LeRobot 的相机类，配置取自 runtime.json，和主控启动时完全一致。
阶段 3 直接用 OpenCV 取画面（不解码），在同一个连接上对比自动曝光和固定曝光。

用 LeRobot 环境的 Python 运行（conda lekiwi_act），在仓库根目录执行，约 1 分钟：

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

# 100 × 100 微秒 = 10 毫秒 = 1/100 秒，远短于 30 帧/秒的一帧（33 毫秒）
MANUAL_EXPOSURE = 100
EXPOSURE_MODES = {0.0: "光圈优先", 1.0: "手动", 2.0: "快门优先", 3.0: "自动"}


def summarize(stamps, skip=0.0):
    """帧到达时刻（秒）-> (帧/秒, 95% 的帧间隔, 最大帧间隔)。开头的 skip 秒不参与统计。"""
    if stamps:
        start = stamps[0] + skip
        stamps = [s for s in stamps if s >= start]
    if len(stamps) < 2:
        return 0.0, float("inf"), float("inf")
    gaps = sorted(b - a for a, b in zip(stamps, stamps[1:]))
    return (len(stamps) - 1) / (stamps[-1] - stamps[0]), gaps[int(len(gaps) * 0.95)], gaps[-1]


def report(label, name, stamps, skip=0.0):
    fps, p95, worst = summarize(stamps, skip)
    if stamps:
        print(
            f"[{name}] {fps:.1f} 帧/秒，95% 的帧间隔 {p95 * 1000:.0f} 毫秒，最大 {worst * 1000:.0f} 毫秒"
        )
    else:
        print(f"[{name}] 没有取到画面")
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


def exposure_state(cap):
    """返回 (可读的描述, 模式代码, 曝光时间)。曝光时间的单位是 100 微秒。"""
    import cv2

    mode = cap.get(cv2.CAP_PROP_AUTO_EXPOSURE)
    value = cap.get(cv2.CAP_PROP_EXPOSURE)
    text = "曝光模式 " + EXPOSURE_MODES.get(mode, f"代码 {mode:g}")
    text += f"，曝光时间 {value / 10:.1f} 毫秒" if value > 0 else f"，曝光时间读数 {value:g}"
    return text, mode, value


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


def open_raw(path):
    import cv2

    cap = cv2.VideoCapture(path, cv2.CAP_V4L2)
    if not cap.isOpened():
        cap.release()
        return None
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cv2.CAP_PROP_FPS, 30)
    return cap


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
    results = {}  # (阶段, 相机) -> 帧/秒
    names = list(configs)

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
            results[("单独", name)] = report("单独", name, stamps)
        finally:
            cam.disconnect()

    print(f"\n===== 阶段 2：两个相机同时出图（主控的实际工作方式），取 {seconds:g} 秒 =====")
    cams = {name: connect(config)[0] for name, config in configs.items()}
    try:
        stamps = measure({name: (lambda c=cam: latest_stamp(c)) for name, cam in cams.items()}, seconds)
        for name in names:
            results[("同时", name)] = report("同时", name, stamps[name])
        print("两个相机此刻的曝光设置：")
        for name, cam in cams.items():
            text, _, _ = exposure_state(cam.videocapture)
            with cam.frame_lock:
                frame = cam.latest_frame.copy()
            print(f"  [{name}] {text}；画面平均亮度 {brightness(frame):.0f}/255")
            save_frame(frame, out_dir / f"{name}.png")
    finally:
        for cam in cams.values():
            cam.disconnect()

    print(f"\n===== 阶段 3：直接用 OpenCV 取画面，对比自动曝光和固定曝光（{MANUAL_EXPOSURE / 10:g} 毫秒）=====")
    import cv2

    caps = {}
    for name, config in configs.items():
        cap = open_raw(config.index_or_path)
        if cap is None:
            print(f"[{name}] 打开失败：{config.index_or_path}")
        else:
            caps[name] = cap
    manual_applied = True
    try:
        if len(caps) == len(names):
            for label, manual in (("自动曝光", False), ("固定曝光", True)):
                print(f"\n--- {label}，各取 {seconds:g} 秒 ---")
                if manual:
                    for cap in caps.values():
                        cap.set(cv2.CAP_PROP_EXPOSURE, MANUAL_EXPOSURE)
                        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)
                        cap.set(cv2.CAP_PROP_EXPOSURE, MANUAL_EXPOSURE)
                    time.sleep(0.5)
                grabbers = {name: Grabber(cap) for name, cap in caps.items()}
                for grabber in grabbers.values():
                    grabber.start()
                try:
                    time.sleep(seconds + 1.0)  # 开头 1 秒是稳定时间，不计入
                finally:
                    for grabber in grabbers.values():
                        grabber.finish()
                for name in names:
                    cap, grabber = caps[name], grabbers[name]
                    # 开头 1 秒的帧不计入
                    results[(label, name)] = report(label, name, grabber.stamps, skip=1.0)
                    text, mode, _ = exposure_state(cap)
                    print(f"    {text}" + ("" if grabber.failures == 0 else f"；取画面失败 {grabber.failures} 次"))
                    if manual and mode != 1:
                        manual_applied = False
                    if cap.grab():
                        ok, frame = cap.retrieve()
                        if ok:
                            print(f"    画面平均亮度 {brightness(frame):.0f}/255")
                            save_frame(frame, out_dir / f"{name}_{'manual' if manual else 'auto'}.png")
    except KeyboardInterrupt:
        pass
    finally:
        for cap in caps.values():
            cap.release()

    print("\n===== 结论 =====")
    alone_ok = all(results.get(("单独", name), 0.0) >= good_fps for name in names)
    both_ok = all(results.get(("同时", name), 0.0) >= good_fps for name in names)
    manual_ok = all(results.get(("固定曝光", name), 0.0) >= good_fps for name in names)
    if both_ok:
        print("两个相机同时出图正常。")
        return 0
    if alone_ok:
        print("单独出图正常、同时出图变慢：两个相机在抢同一条 USB 通道的带宽。")
    elif not manual_applied:
        print("单独出图就偏慢，但相机不接受固定曝光，无法判断是不是曝光时间造成的。")
    elif manual_ok:
        print("固定曝光后恢复到目标帧率：光线不足时自动曝光把帧率拉低了。")
    elif ("固定曝光", names[0]) in results:
        print("固定曝光后仍然偏慢：相机或驱动本身达不到目标帧率。")
    else:
        print("阶段 3 没有跑成。")
    print("把上面的完整输出发回来。")
    return 1


if __name__ == "__main__":
    sys.exit(main())
