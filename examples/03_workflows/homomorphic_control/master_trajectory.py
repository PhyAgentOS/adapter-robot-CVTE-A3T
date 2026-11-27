#!/usr/bin/env python3
"""模拟主臂：按 tick 发布 JointState（输出名 state，与真主臂节点一致），用于离线验证同构控制链路。

轨迹分两段：
- 前 --seconds 秒：以 HOME 为中心，6 个关节做不同频率的正弦摆动，夹爪往复开合；
  最后 2 秒幅值逐渐收到 0，平滑回到 HOME；
- 之后：保持 HOME，用于统计静止时的姿态误差。
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "src"))

from dora import Node  # noqa: E402
from forge_msgs import JointState  # noqa: E402

from robots_cvte_a3t.constants import ALL_JOINTS, HOME  # noqa: E402

FREQS_HZ = (0.15, 0.2, 0.25, 0.3, 0.35, 0.4)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--seconds", type=float, default=20.0, help="摆动时长")
    parser.add_argument("--amplitude", type=float, default=0.2, help="关节摆幅 rad")
    args = parser.parse_args(argv)
    node = Node()
    start = None
    for event in node:
        if event["type"] in ("STOP", "ERROR"):
            break
        if event["type"] != "INPUT" or event["id"] != "tick":
            continue
        start = start or time.monotonic()
        t = time.monotonic() - start
        # 最后 2 s 幅值线性收到 0，平滑回到 HOME，避免人为阶跃
        envelope = min(1.0, max(0.0, (args.seconds - t) / 2.0))
        joints = [h + envelope * args.amplitude * math.sin(2 * math.pi * f * t) for h, f in zip(HOME, FREQS_HZ)]
        gripper = envelope * (0.035 + 0.03 * math.sin(2 * math.pi * 0.2 * t))
        node.send_output("state", JointState(name=list(ALL_JOINTS), position=joints + [gripper]).to_arrow())
    return 0


if __name__ == "__main__":
    sys.exit(main())
