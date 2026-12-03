#!/usr/bin/env python3
"""Dora 仿真关节 sweep，对应验收第 7 项和第 11 项的仿真部分，也用于录制仿真视频。

计划逻辑与真机第 8 项（examples/01_sdk_tests/joint_range_sweep.py）相同：
- 回到 HOME；每个关节依次走 最小 -> 最大 -> 归零，其余关节保持 HOME；
  0° 不在范围内的关节，"归零"回到 HOME 参考位；
- 每段平均角速度 ≤ --speed（默认 10 deg/s，与真机相同）、时长 ≥ 3 s，按三次平滑曲线插值，
  每个 tick 发一帧完整的 6 关节命令；
- 最后夹爪 0 -> 最大 -> 0（每段 2 s）。
范围用 --limits 选择：
- work（默认）：constants.SIM_SWEEP_LIMITS_DEG，按 lerobot-a3 的关节行程和工作面高度推导，夹爪能下到台面附近；
- safe：现场安全范围，与真机第 8 项完全相同。

每段插值结束后，读 mujoco 的 proprio_state：
- 连续 0.2 s 在容差内（6 个关节最大误差 ≤ 0.02 rad，夹爪 ≤ 2 mm），记为到位；
- 插值结束后超过 --timeout 秒仍未到位，记为失败。

碰撞检查：每收到一帧仿真状态，就用同一个 MuJoCo 模型（assets/mjcf/scene.xml）按该姿态算一次接触。
mujoco_sim 的 sim_status 不报告接触，所以在这里复算；仿真里碰撞本身也会把臂挡住。
任何接触（臂对地面、不相邻连杆之间）都判该段失败。

每段写一行 JSONL。
"""

from __future__ import annotations

import argparse
import json
import logging
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src"))

import mujoco  # noqa: E402
from dora import Node  # noqa: E402
from forge_msgs import JointCommand, JointState  # noqa: E402

from robots_cvte_a3t.constants import (  # noqa: E402
    ALL_JOINTS,
    ARM_JOINTS,
    GRIPPER_JOINT,
    GRIPPER_LIMITS,
    HOME,
    SAFE_LIMITS,
    SIM_SWEEP_LIMITS,
)
from robots_cvte_a3t.sim_check import pose_contacts, summarize  # noqa: E402
from robots_cvte_a3t.sweep import range_sweep_plan, segment_duration, smoothstep  # noqa: E402

logger = logging.getLogger("joint_sweep")
SCENE = ROOT / "assets" / "mjcf" / "scene.xml"
GRIPPER_INSET = 0.002  # m
GRIPPER_SEGMENT_S = 2.0
ARM_TOL = 0.02  # rad
GRIPPER_TOL = 0.002  # m
STABLE_S = 0.2
LIMITS = {"work": SIM_SWEEP_LIMITS, "safe": SAFE_LIMITS}


def build_segments(limits: dict[str, tuple[float, float]], speed_deg: float) -> list[dict]:
    segments: list[dict] = []
    previous = list(HOME)
    for step in range_sweep_plan(limits):
        segments.append(
            {
                "kind": "arm",
                "joint": step.joint,
                "waypoint": step.waypoint,
                "reference": step.reference,
                "start": previous,
                "target": list(step.target),
                "duration": segment_duration(previous, step.target, speed_deg=speed_deg),
            }
        )
        previous = list(step.target)
    g_prev = 0.0
    for waypoint, value in (("min", GRIPPER_LIMITS[0]), ("max", GRIPPER_LIMITS[1] - GRIPPER_INSET), ("zero", 0.0)):
        segments.append(
            {
                "kind": "gripper",
                "joint": GRIPPER_JOINT,
                "waypoint": waypoint,
                "reference": None,
                "start": g_prev,
                "target": value,
                "duration": GRIPPER_SEGMENT_S,
            }
        )
        g_prev = value
    return segments


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--timeout", type=float, default=8.0, help="插值结束后最长等待秒数")
    parser.add_argument("--output", default="validation_output/sim_sweep_dora.jsonl")
    parser.add_argument("--limits", choices=tuple(LIMITS), default="work", help="sweep 范围，见文件头说明")
    parser.add_argument("--speed", type=float, default=10.0, help="平均角速度上限 deg/s")
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")

    model = mujoco.MjModel.from_xml_path(str(SCENE))
    check_data = mujoco.MjData(model)
    segments = build_segments(LIMITS[args.limits], args.speed)
    total_s = sum(s["duration"] for s in segments)
    logger.info("计划 %d 段，插值时长合计 %.0f s（范围 %s，≤ %.0f deg/s）", len(segments), total_s, args.limits, args.speed)

    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    results: list[bool] = []
    node = Node()
    latest: JointState | None = None
    index = -1  # -1 表示先发送一次完整 HOME 命令
    seg_start = 0.0
    stable_since: float | None = None
    seg_contacts: list = []
    gripper_cmd = 0.0

    with output.open("w", encoding="utf-8") as handle:
        for event in node:
            if event["type"] in ("STOP", "ERROR"):
                break
            if event["type"] != "INPUT":
                continue
            if event["id"] == "state":
                latest = JointState.from_arrow(event["value"])
                if index >= 0:
                    positions = dict(zip(latest.name, latest.position))
                    arm = [float(positions[n]) for n in ARM_JOINTS]
                    found = pose_contacts(model, check_data, arm, float(positions.get(GRIPPER_JOINT, 0.0)))
                    if found:
                        seg_contacts += found
                continue
            if event["id"] != "tick" or latest is None:
                continue
            now = time.monotonic()

            if index == -1:
                node.send_output(
                    "action",
                    JointCommand(name=list(ALL_JOINTS), mode="position", position=list(HOME) + [0.0]).to_arrow(),
                )
                index, seg_start, stable_since, seg_contacts = 0, now, None, []
                continue
            if index >= len(segments):
                break

            seg = segments[index]
            elapsed = now - seg_start
            s = smoothstep(elapsed / seg["duration"])
            if seg["kind"] == "arm":
                cmd = [a + (b - a) * s for a, b in zip(seg["start"], seg["target"])]
                node.send_output("action", JointCommand(name=list(ARM_JOINTS), mode="position", position=cmd).to_arrow())
            else:
                gripper_cmd = seg["start"] + (seg["target"] - seg["start"]) * s
                node.send_output(
                    "action", JointCommand(name=[GRIPPER_JOINT], mode="position", position=[gripper_cmd]).to_arrow()
                )
            if elapsed < seg["duration"]:
                continue

            positions = dict(zip(latest.name, latest.position))
            if seg["kind"] == "arm":
                actual = [float(positions[n]) for n in ARM_JOINTS]
                error = max(abs(a - t) for a, t in zip(actual, seg["target"]))
                tolerance = ARM_TOL
            else:
                actual = float(positions[GRIPPER_JOINT])
                error = abs(actual - seg["target"])
                tolerance = GRIPPER_TOL
            if error <= tolerance:
                stable_since = stable_since or now
            else:
                stable_since = None
            reached = stable_since is not None and now - stable_since >= STABLE_S
            if not reached and elapsed - seg["duration"] < args.timeout:
                continue

            contact_summary = summarize(seg_contacts)
            passed = reached and not contact_summary
            results.append(passed)
            record = {
                "joint": seg["joint"],
                "waypoint": seg["waypoint"],
                "reference": seg["reference"],
                "duration_s": seg["duration"],
                "settle_s": round(elapsed - seg["duration"], 3),
                "max_error": round(error, 6),
                "tolerance": tolerance,
                "contacts": contact_summary,
                "reached": reached,
                "pass": passed,
            }
            if seg["kind"] == "arm":
                record["target_deg"] = [round(math.degrees(v), 3) for v in seg["target"]]
                record["actual_deg"] = [round(math.degrees(v), 3) for v in actual]
            else:
                record["target"] = round(seg["target"], 6)
                record["actual"] = round(actual, 6)
            handle.write(json.dumps(record, ensure_ascii=False) + "\n")
            handle.flush()
            logger.info(
                "[%d/%d] %s %s：误差 %.4f，%s%s",
                index + 1,
                len(segments),
                seg["joint"],
                seg["waypoint"],
                error,
                "到位" if reached else "未到位",
                f"，接触 {contact_summary}" if contact_summary else "，无接触",
            )
            index, seg_start, stable_since, seg_contacts = index + 1, now, None, []

    passed = sum(results)
    logger.info("sweep 结束：%d/%d 段通过（到位且无接触），记录 %s", passed, len(segments), output)
    return 0 if passed == len(segments) else 1


if __name__ == "__main__":
    sys.exit(main())
