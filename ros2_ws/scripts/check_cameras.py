"""两路相机按真机主控的同一份配置同时出图，测量各自的帧率。

两个相机只支持未压缩的 YUYV 格式，同时以 30 帧/秒出图对 USB 带宽有要求，
这里实测确认。配置直接取自 runtime.json，和主控启动时用的完全一致。

用 LeRobot 环境的 Python 运行（conda lekiwi_act）：

    python check_cameras.py                # 取 10 秒
    python check_cameras.py --seconds 20
"""

import argparse
import json
import sys
import time
from pathlib import Path

WS = Path(__file__).resolve().parents[1]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", default=str(WS / "config" / "runtime.json"))
    parser.add_argument("--seconds", type=float, default=10.0, help="两个相机同时取画面的时长")
    args = parser.parse_args()

    sys.path.insert(0, str(WS / "runtime"))
    import start_host  # noqa: E402  与主控共用同一份相机配置
    from lerobot.cameras.opencv import OpenCVCamera  # noqa: E402

    cfg = json.loads(Path(args.config).read_text())
    expected_fps = cfg["fps"]
    out_dir = Path.cwd() / "outputs" / "camera_check"

    cams = {}
    ok = True
    for name, config in start_host.camera_configs(cfg).items():
        if isinstance(config.index_or_path, str) and not Path(config.index_or_path).exists():
            print(f"[{name}] 设备不存在：{config.index_or_path}")
            ok = False
            continue
        cam = OpenCVCamera(config)
        started = time.perf_counter()
        try:
            cam.connect(warmup=True)
        except Exception as exc:
            print(f"[{name}] {config.index_or_path} 连接失败（{time.perf_counter() - started:.1f} 秒）：{exc}")
            ok = False
            continue
        with cam.frame_lock:
            shape = cam.latest_frame.shape if cam.latest_frame is not None else None
        print(
            f"[{name}] {config.index_or_path} 连接成功，用时 {time.perf_counter() - started:.1f} 秒，"
            f"画面 高×宽 = {shape[0]}×{shape[1] if shape else '?'}"
        )
        cams[name] = cam

    if len(cams) < 2:
        for cam in cams.values():
            cam.disconnect()
        print("\n两个相机没有全部连上，无法测同时出图。")
        return 1

    print(f"\n两个相机同时取画面 {args.seconds:g} 秒...\n")
    frames = dict.fromkeys(cams, 0)
    stalls = dict.fromkeys(cams, 0)
    seen = dict.fromkeys(cams)
    last_new = dict.fromkeys(cams)
    started = time.perf_counter()
    for name in cams:
        last_new[name] = started
    try:
        while time.perf_counter() - started < args.seconds:
            for name, cam in cams.items():
                with cam.frame_lock:
                    stamp = cam.latest_timestamp
                now = time.perf_counter()
                if stamp != seen[name]:
                    seen[name], last_new[name] = stamp, now
                    frames[name] += 1
                elif now - last_new[name] > 0.5:
                    stalls[name] += 1
                    last_new[name] = now
            time.sleep(0.002)
    except KeyboardInterrupt:
        pass
    duration = time.perf_counter() - started

    out_dir.mkdir(parents=True, exist_ok=True)
    print("===== 结果 =====")
    for name, cam in cams.items():
        fps = frames[name] / duration
        alive = cam.thread is not None and cam.thread.is_alive()
        verdict = "正常" if fps >= 0.9 * expected_fps and stalls[name] == 0 else "偏低"
        if verdict != "正常":
            ok = False
        print(
            f"{name}: {fps:.1f} 帧/秒（目标 {expected_fps}），卡顿 {stalls[name]} 次，"
            f"取画面线程{'在运行' if alive else '已停止'} -> {verdict}"
        )
        with cam.frame_lock:
            latest = None if cam.latest_frame is None else cam.latest_frame.copy()
        if latest is not None:
            path = out_dir / f"{name}.png"
            try:
                from PIL import Image

                Image.fromarray(latest).save(path)
                print(f"    最后一帧已存到 {path}")
            except Exception as exc:
                print(f"    存图失败：{exc}")
        cam.disconnect()
    print("\n两个相机同时出图" + ("正常。" if ok else "有问题，把上面的输出发回来。"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
