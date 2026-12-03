#!/usr/bin/env python3
"""测试动作源：每个 tick 发一帧完整 JointCommand，用于验证 Dora 链路（验收第 10、11 项）。

- 6 个关节以 HOME 为中心做正弦摆动，夹爪往复开合，持续 --seconds 秒；
- 关节目标裁剪到现场安全范围（constants.SAFE_LIMITS_DEG），仿真和真机收到的命令完全相同；
- 之后发一次 HOME，并统计收到的 proprio_state 帧数和最大跟踪误差；
- 每秒打印一次计数，作为 test_action_source -> mujoco 有流量的证据。
"""

from __future__ import annotations

import argparse
import logging
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "src"))

from dora import Node  # noqa: E402
from forge_msgs import JointCommand, JointState  # noqa: E402

from robots_cvte_a3t.constants import ALL_JOINTS, ARM_JOINTS, GRIPPER_LIMITS, HOME, SAFE_LIMITS  # noqa: E402

logger = logging.getLogger("test_action_source")
FREQS_HZ = (0.20, 0.25, 0.30, 0.35, 0.40, 0.45)


def command_at(t: float, amplitude: float) -> list[float]:
    values = []
    for index, name in enumerate(ARM_JOINTS):
        lower, upper = SAFE_LIMITS[name]
        value = HOME[index] + amplitude * math.sin(2 * math.pi * FREQS_HZ[index] * t)
        values.append(min(max(value, lower), upper))
    mid = 0.5 * (GRIPPER_LIMITS[0] + GRIPPER_LIMITS[1])
    values.append(mid + 0.4 * (GRIPPER_LIMITS[1] - GRIPPER_LIMITS[0]) * math.sin(2 * math.pi * 0.3 * t))
    return values


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--seconds", type=float, default=20.0)
    parser.add_argument("--amplitude", type=float, default=0.2, help="关节正弦幅值 rad")
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")

    node = Node()
    start = None
    sent = received = 0
    last_log = 0.0
    last_command: list[float] | None = None
    max_error = 0.0
    for event in node:
        if event["type"] in ("STOP", "ERROR"):
            break
        if event["type"] != "INPUT":
            continue
        now = time.monotonic()
        if event["id"] == "state":
            state = JointState.from_arrow(event["value"])
            received += 1
            if last_command is not None and start is not None and now - start > 1.0:
                positions = dict(zip(state.name, state.position))
                errors = [abs(positions[n] - c) for n, c in zip(ARM_JOINTS, last_command) if n in positions]
                max_error = max([max_error, *errors])
            continue
        if event["id"] != "tick":
            continue
        start = start or now
        elapsed = now - start
        if elapsed > args.seconds:
            node.send_output(
                "action", JointCommand(name=list(ALL_JOINTS), mode="position", position=list(HOME) + [0.0]).to_arrow()
            )
            break
        last_command = command_at(elapsed, args.amplitude)
        node.send_output(
            "action", JointCommand(name=list(ALL_JOINTS), mode="position", position=last_command).to_arrow()
        )
        sent += 1
        if now - last_log >= 1.0:
            last_log = now
            logger.info("t=%.1fs sent=%d received_state=%d max_track_err=%.4f rad", elapsed, sent, received, max_error)
    logger.info("done: sent=%d received_state=%d max_track_err=%.4f rad", sent, received, max_error)
    return 0 if sent > 0 and received > 0 else 1


if __name__ == "__main__":
    sys.exit(main())
