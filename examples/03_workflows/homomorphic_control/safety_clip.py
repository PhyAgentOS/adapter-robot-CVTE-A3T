#!/usr/bin/env python3
"""把主臂姿态裁剪到与真机从臂相同的范围，作为仿真从臂的 master_state 转发（验收第 12 项）。

--limits 必须与真机从臂驱动的 --safe-limits 一致，仿真和真机的跟随目标才相同：
- controller（默认，同构遥操用）：控制器限位（与 URDF 相同）内缩 0.05 rad，主臂能到的姿态从臂都跟随；
- safe：现场安全范围 constants.SAFE_LIMITS_DEG。

夹爪裁到仿真行程 0–0.074 m。每 5 s 打印一次主臂超出范围的帧数。

输入 state（主臂 JointState），输出 master_state（JointState）。
"""

from __future__ import annotations

import argparse
import logging
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "src"))

from dora import Node  # noqa: E402
from forge_msgs import JointState  # noqa: E402

from robots_cvte_a3t.constants import GRIPPER_JOINT, GRIPPER_LIMITS, JOINT_LIMITS, SAFE_LIMITS  # noqa: E402

logger = logging.getLogger("safety_clip")
LIMIT_MARGIN = 0.05  # rad，与驱动 DriverConfig.limit_margin 默认值相同
LIMITS: dict[str, dict[str, tuple[float, float]]] = {
    "controller": {name: (lo + LIMIT_MARGIN, hi - LIMIT_MARGIN) for name, (lo, hi) in JOINT_LIMITS.items()},
    "safe": dict(SAFE_LIMITS),
}


def clip_state(state: JointState, limits: dict[str, tuple[float, float]]) -> tuple[JointState, list[str]]:
    """返回裁剪后的状态和被裁剪的关节名。"""
    names = list(state.name)
    positions: list[float] = []
    clipped: list[str] = []
    for name, value in zip(names, state.position):
        value = float(value)
        if name in limits:
            lo, hi = limits[name]
        elif name == GRIPPER_JOINT:
            lo, hi = GRIPPER_LIMITS
        else:
            positions.append(value)
            continue
        out = min(max(value, lo), hi)
        if out != value and name != GRIPPER_JOINT:
            clipped.append(name)
        positions.append(out)
    return JointState(name=names, position=positions), clipped


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--limits", choices=tuple(LIMITS), default="controller")
    args = parser.parse_args(argv)
    limits = LIMITS[args.limits]
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    logger.info("仿真从臂跟随范围：%s", args.limits)
    node = Node()
    frames = outside = 0
    joints: set[str] = set()
    last_log = time.monotonic()
    for event in node:
        if event["type"] in ("STOP", "ERROR"):
            break
        if event["type"] != "INPUT" or event["id"] != "state":
            continue
        state, clipped = clip_state(JointState.from_arrow(event["value"]), limits)
        node.send_output("master_state", state.to_arrow())
        frames += 1
        if clipped:
            outside += 1
            joints.update(clipped)
        now = time.monotonic()
        if now - last_log >= 5.0:
            if outside:
                logger.warning("近 5 s 主臂有 %d/%d 帧超出跟随范围（%s），从臂停在范围边界", outside, frames, "、".join(sorted(joints)))
            frames = outside = 0
            joints.clear()
            last_log = now
    return 0


if __name__ == "__main__":
    sys.exit(main())
