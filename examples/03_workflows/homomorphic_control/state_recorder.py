#!/usr/bin/env python3
"""同构控制记录节点：把 master / follower / sim 三路 JointState 按接收时间写成 JSONL。

每行：{"t": 单调时间 s, "src": "master|follower|sim", "name": [...], "position": [...]}
到 --seconds 秒后自动退出；结果交给 compare_homomorphic.py 计算误差。
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

from dora import Node
from forge_msgs import JointState


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seconds", type=float, default=30.0)
    args = parser.parse_args(argv)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    node = Node()
    start = time.monotonic()
    counts: dict[str, int] = {}
    with args.output.open("w", encoding="utf-8") as handle:
        for event in node:
            if event["type"] in ("STOP", "ERROR"):
                break
            if event["type"] != "INPUT":
                continue
            now = time.monotonic() - start
            if now > args.seconds:
                break
            state = JointState.from_arrow(event["value"])
            src = event["id"]
            counts[src] = counts.get(src, 0) + 1
            handle.write(
                json.dumps({"t": round(now, 4), "src": src, "name": list(state.name), "position": [round(float(v), 6) for v in state.position]})
                + "\n"
            )
    print(f"state_recorder: {counts} -> {args.output}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
