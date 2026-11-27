#!/usr/bin/env python3
"""Dora 视频节点：把 mujoco_sim 输出的图像写成 MP4（仿真验收视频）。

输出：recordings/sim/<日期>_<tag>/<camera>.mp4 和 summary.json。
每帧左上角叠加 "MuJoCo sim | <tag> | 本机时间"。到 --seconds 秒或输入结束时收尾。
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2
from dora import Node
from forge_msgs import Image

ROOT = Path(__file__).resolve().parents[3]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tag", required=True)
    parser.add_argument("--camera", default="overview")
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--seconds", type=float, default=60.0)
    args = parser.parse_args(argv)
    outdir = ROOT / "recordings" / "sim" / f"{datetime.now():%Y-%m-%d}_{args.tag}"
    outdir.mkdir(parents=True, exist_ok=True)
    path = outdir / f"{args.camera}.mp4"

    node = Node()
    writer = None
    frames = 0
    start_wall = datetime.now()
    start = time.monotonic()
    for event in node:
        if event["type"] in ("STOP", "ERROR"):
            break
        if event["type"] != "INPUT" or event["id"] != "image":
            continue
        if time.monotonic() - start > args.seconds:
            break
        frame = cv2.cvtColor(Image.from_arrow(event["value"]).to_numpy(), cv2.COLOR_RGB2BGR)
        if writer is None:
            height, width = frame.shape[:2]
            writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), args.fps, (width, height))
        stamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
        cv2.rectangle(frame, (0, 0), (frame.shape[1], 30), (0, 0, 0), -1)
        cv2.putText(frame, f"MuJoCo sim | {args.tag} | {stamp}", (10, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        writer.write(frame)
        frames += 1
    if writer is not None:
        writer.release()
    summary = {
        "tag": args.tag,
        "camera": args.camera,
        "file": path.name,
        "start": start_wall.isoformat(timespec="milliseconds"),
        "end": datetime.now().isoformat(timespec="milliseconds"),
        "frames": frames,
    }
    (outdir / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"video_writer: {summary}", flush=True)
    return 0 if frames else 1


if __name__ == "__main__":
    sys.exit(main())
