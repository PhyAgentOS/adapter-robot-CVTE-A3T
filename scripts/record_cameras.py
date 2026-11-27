#!/usr/bin/env python3
"""用现场的奥比中光相机录制测试视频（真机验收视频）。

- 每路相机一个线程，640x480@30 RGB，写成独立 MP4：recordings/real/<日期>_<tag>/<相机名>.mp4；
- 每帧左上角叠加相机名和本机时间，便于和测试日志对时；
- 同一目录写 summary.json：起止时间、各路帧数、实测帧率、最长帧间隔。
- 目录规则见 recordings/README.md。

只开彩色流，不修改相机的曝光、白平衡等任何参数，不影响其他项目的相机设置。
相机序列号属于设备标识，放在本地 config/cameras.yaml（不入库），
格式见 config/cameras.example.yaml。

结束方式：
- 到 --duration 秒自动停；
- 或者收到 SIGINT / SIGTERM（Ctrl-C 或 kill -INT），正常收尾并写完文件。

用法（仓库根目录）：
    python scripts/record_cameras.py --tag 103_sdk_tests                # 一直录到 Ctrl-C
    python scripts/record_cameras.py --tag camera_smoke --duration 5    # 录 5 秒
"""

from __future__ import annotations

import argparse
import json
import signal
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG = ROOT / "config" / "cameras.yaml"
WIDTH, HEIGHT, FPS = 640, 480, 30


def open_camera(ob, context, serial: str):
    devices = context.query_devices()
    serials = [devices.get_device_serial_number_by_index(i) for i in range(devices.get_count())]
    if serial not in serials:
        raise RuntimeError(f"找不到相机 {serial}，当前在线 {serials}")
    device = devices.get_device_by_serial_number(serial)
    pipeline = ob.Pipeline(device)
    profiles = pipeline.get_stream_profile_list(ob.OBSensorType.COLOR_SENSOR)
    chosen = None
    for k in range(profiles.get_count()):
        p = profiles.get_stream_profile_by_index(k).as_video_stream_profile()
        if (p.get_width(), p.get_height(), p.get_fps()) == (WIDTH, HEIGHT, FPS) and p.get_format() == ob.OBFormat.RGB:
            chosen = p
            break
    if chosen is None:
        raise RuntimeError(f"相机 {serial} 不支持 RGB {WIDTH}x{HEIGHT}@{FPS}")
    config = ob.Config()
    config.enable_stream(chosen)
    pipeline.start(config)
    return pipeline


class Recorder(threading.Thread):
    def __init__(self, name: str, pipeline, path: Path, stop: threading.Event) -> None:
        super().__init__(name=f"rec-{name}", daemon=True)
        self.camera = name
        self.pipeline = pipeline
        self.path = path
        self.stop_event = stop
        self.stamps: list[float] = []
        self.errors = 0
        self.writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), FPS, (WIDTH, HEIGHT))
        if not self.writer.isOpened():
            raise RuntimeError(f"无法创建视频文件 {path}")

    def run(self) -> None:
        try:
            while not self.stop_event.is_set():
                frames = self.pipeline.wait_for_frames(500)
                color = frames.get_color_frame() if frames is not None else None
                if color is None:
                    self.errors += 1
                    continue
                data = np.asanyarray(color.get_data())
                if data.size != WIDTH * HEIGHT * 3:
                    self.errors += 1
                    continue
                now = time.time()
                image = cv2.cvtColor(data.reshape(HEIGHT, WIDTH, 3), cv2.COLOR_RGB2BGR)
                stamp = datetime.fromtimestamp(now).strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
                cv2.rectangle(image, (0, 0), (WIDTH, 26), (0, 0, 0), -1)
                cv2.putText(image, f"{self.camera}  {stamp}", (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
                self.writer.write(image)
                self.stamps.append(now)
        finally:
            self.writer.release()
            try:
                self.pipeline.stop()
            except Exception:  # noqa: BLE001
                pass

    def summary(self) -> dict:
        intervals = np.diff(self.stamps) if len(self.stamps) > 1 else np.array([])
        duration = self.stamps[-1] - self.stamps[0] if len(self.stamps) > 1 else 0.0
        return {
            "file": self.path.name,
            "frames": len(self.stamps),
            "fps": round((len(self.stamps) - 1) / duration, 2) if duration > 0 else None,
            "max_gap_ms": round(float(intervals.max()) * 1000, 1) if intervals.size else None,
            "read_errors": self.errors,
        }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--tag", required=True, help="测试名，用于目录名，如 103_sdk_tests")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--outdir", type=Path, default=None, help="默认 recordings/real/<日期>_<tag>/")
    parser.add_argument("--duration", type=float, default=0.0, help="录制秒数，0 表示录到收到停止信号")
    args = parser.parse_args(argv)

    import pyorbbecsdk as ob

    cameras = yaml.safe_load(args.config.read_text(encoding="utf-8"))["cameras"]
    if args.outdir is None:
        args.outdir = ROOT / "recordings" / "real" / f"{datetime.now():%Y-%m-%d}_{args.tag}"
    if args.outdir.exists() and any(args.outdir.iterdir()):
        print(f"目录已存在且非空，换一个 --tag：{args.outdir}", file=sys.stderr)
        return 1
    args.outdir.mkdir(parents=True, exist_ok=True)
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())

    context = ob.Context()
    recorders: list[Recorder] = []
    for name, spec in cameras.items():
        try:
            pipeline = open_camera(ob, context, str(spec["serial"]))
        except Exception as exc:  # noqa: BLE001
            if spec.get("required", False):
                print(f"必需相机 {name} 打开失败：{exc}", file=sys.stderr)
                stop.set()
                for recorder in recorders:
                    recorder.join(timeout=3)
                return 1
            print(f"跳过 {name}：{exc}", file=sys.stderr)
            continue
        recorders.append(Recorder(name, pipeline, args.outdir / f"{name}.mp4", stop))

    started = datetime.now().isoformat(timespec="milliseconds")
    for recorder in recorders:
        recorder.start()
    print(f"开始录制 {[r.camera for r in recorders]} -> {args.outdir}（{started}）", flush=True)
    deadline = time.monotonic() + args.duration if args.duration > 0 else None
    while not stop.is_set():
        if deadline and time.monotonic() >= deadline:
            stop.set()
        time.sleep(0.1)
    for recorder in recorders:
        recorder.join(timeout=5)

    report = {
        "tag": args.tag,
        "start": started,
        "end": datetime.now().isoformat(timespec="milliseconds"),
        "cameras": {r.camera: r.summary() for r in recorders},
    }
    (args.outdir / "summary.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False), flush=True)
    return 0 if recorders and all(r.stamps for r in recorders) else 1


if __name__ == "__main__":
    sys.exit(main())
