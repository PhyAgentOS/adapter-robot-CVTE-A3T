#!/usr/bin/env python3
"""真机逐关节最小/最大/归零测试（验收第 8 项），只在现场确认的安全范围内运动。

默认只打印计划并做安全预检；加 --execute 才会让臂运动。

流程：
1. 低速回到 HOME [0, 90, -60, 55, 0, 0] deg；
2. 每个关节依次走 最小 -> 最大 -> 归零，其余关节保持 HOME：
   - J1、J5、J6 的 0° 在安全范围内，"归零"即回到 0°；
   - J2、J3、J4 的 0° 不在安全范围内（J2=0° 大臂水平朝后，J3=0° 小臂完全折叠），
     "归零"改为回到 HOME 参考位，记录中注明 reference=home；
3. 回到测试前的姿态。

计划由 robots_cvte_a3t.sweep.range_sweep_plan 生成，仿真 sweep（第 7 项）用的是同一份。

安全措施：
- 范围取现场安全范围 robots_cvte_a3t.constants.SAFE_LIMITS_DEG（现场确认后才可修改，
  驱动和仿真也用它），并且离控制器限位 ≥ 0.05 rad；
- 预检：用 URDF 正运动学对每段路径插值，指尖（gripper_base 系 z=0.17 m，按卷尺实测取值）
  离底座安装面低于 --min-tip-z（默认 0.10 m）就拒绝执行；
- 平均速度 ≤ --speed（默认 10 deg/s），每段 ≥ 3 s，用 move_joint 的 PVT 模式同步执行；
- 任何异常或 Ctrl-C 都调用 stop_task(at_once=True) 停在原地，伺服保持使能，不会掉臂；
- 不切换控制模式，不改速度、工具等持久设置。

用法：
    python joint_range_sweep.py --ip 10.42.0.104              # 只看计划和预检
    python joint_range_sweep.py --ip 10.42.0.104 --execute
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np

from _sdk_common import (
    ARM_JOINTS,
    LIMIT_INSET,
    ROOT,
    NotReady,
    connect,
    controller_limits,
    mean_joint_pos,
    require_ready,
    status_summary,
)
from robots_cvte_a3t.sweep import range_sweep_plan
from robots_cvte_a3t.urdf_fk import UrdfModel

# 指尖近似点（gripper_base 系）。2026-11-26 卷尺实测：测前姿态下 103 指尖离平台 16 cm、104 为 18 cm，
# 反推指尖在法兰外 0.159 / 0.152 m，取 0.17 m（多留 1 cm）。只用于安全预检，不是 t_ee 标定。
# （当天第 8 项执行时用的是现场估计值反推的 0.20 m，更保守。）
TIP = np.array([0.0012, 0.0, 0.17, 1.0])
POS_TOL = 0.01  # rad，大范围运动的到位判据


def tip_z(model: UrdfModel, q: list[float]) -> float:
    pose = model.link_poses(dict(zip(ARM_JOINTS, q)))["gripper_base"]
    return float((pose @ TIP)[2])


def segment_min_z(model: UrdfModel, a: list[float], b: list[float], steps: int = 40) -> float:
    return min(tip_z(model, list(np.array(a) + (np.array(b) - np.array(a)) * s)) for s in np.linspace(0, 1, steps))


def build_plan(start: list[float]) -> list[dict]:
    plan = []
    for waypoint in range_sweep_plan():
        step = {"joint": waypoint.joint, "waypoint": waypoint.waypoint, "target": list(waypoint.target)}
        if waypoint.reference is not None:
            step["reference"] = waypoint.reference
        plan.append(step)
    plan.append({"joint": "all", "waypoint": "restore", "target": list(start)})
    return plan


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--ip", required=True)
    parser.add_argument("--speed", type=float, default=10.0, help="平均角速度上限 deg/s")
    parser.add_argument("--min-tip-z", type=float, default=0.10, help="指尖离底座安装面的最低高度 m")
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--output", type=Path, default=Path("validation_output/joint_range_sweep.jsonl"))
    args = parser.parse_args(argv)
    if not 0 < args.speed <= 15:
        parser.error("--speed 必须在 (0, 15] deg/s")

    model = UrdfModel(ROOT / "assets" / "urdf" / "carm_a3t.urdf")
    arm, kernel = connect(args.ip)
    records: list[dict] = []
    moving = False  # 只有开始下发运动后，出错才需要 stop_task
    try:
        summary = require_ready(arm)
        limits = controller_limits(arm)
        start = mean_joint_pos(arm)
        plan = build_plan(start)
        print(f"{args.ip} {summary}")
        print("测前姿态 (deg):", [round(math.degrees(v), 2) for v in start])

        previous = start
        lowest = 9.0
        for step in plan:
            target = step["target"]
            for k, (lo, hi) in enumerate(limits):
                if not lo + LIMIT_INSET <= target[k] <= hi - LIMIT_INSET:
                    raise NotReady(f"{step['joint']} {step['waypoint']}：{ARM_JOINTS[k]} 目标超出控制器限位内缩范围")
            delta = max(abs(math.degrees(t - p)) for t, p in zip(target, previous))
            step["duration"] = round(max(3.0, delta / args.speed), 1)
            step["min_tip_z"] = round(segment_min_z(model, previous, target), 3)
            lowest = min(lowest, step["min_tip_z"])
            if step["min_tip_z"] < args.min_tip_z:
                raise NotReady(f"{step['joint']} {step['waypoint']} 路径上指尖最低 {step['min_tip_z']} m < {args.min_tip_z} m，拒绝执行")
            shown = ", ".join(f"{math.degrees(v):+.0f}" for v in target)
            note = f"（归零参考={step['reference']}）" if "reference" in step else ""
            print(f"  {step['joint']:6s} {step['waypoint']:7s} -> [{shown}] deg  {step['duration']:4.1f} s  指尖最低 {step['min_tip_z']:.3f} m {note}")
            previous = target
        total = sum(s["duration"] for s in plan)
        print(f"预检通过：{len(plan)} 段，运动约 {total:.0f} s，全程指尖最低 {lowest:.3f} m（阈值 {args.min_tip_z} m）")
        if not args.execute:
            print("未加 --execute，只打印计划，臂未运动。")
            return 0

        moving = True
        for step in plan:
            t0 = time.monotonic()
            if not kernel.move_joint(step["target"], desire_time=step["duration"], is_sync=True):
                raise NotReady(f"{step['joint']} {step['waypoint']} move_joint 未被控制器接受")
            time.sleep(0.3)
            actual = mean_joint_pos(arm)
            error = max(abs(a - t) for a, t in zip(actual, step["target"]))
            record = {
                "ip": args.ip,
                "time": datetime.now().isoformat(timespec="seconds"),
                "joint": step["joint"],
                "waypoint": step["waypoint"],
                "reference": step.get("reference"),
                "target_deg": [round(math.degrees(v), 3) for v in step["target"]],
                "actual_deg": [round(math.degrees(v), 3) for v in actual],
                "max_error_rad": round(error, 6),
                "duration_s": step["duration"],
                "elapsed_s": round(time.monotonic() - t0, 2),
                "min_tip_z_m": step["min_tip_z"],
                "pass": error <= POS_TOL,
            }
            records.append(record)
            print(f"  {step['joint']:6s} {step['waypoint']:7s} 最大误差 {error:.4f} rad  {'OK' if record['pass'] else 'FAIL'}")
            if not record["pass"]:
                raise NotReady("到位误差超标，停止测试")
    except (KeyboardInterrupt, Exception) as exc:  # noqa: BLE001
        if not moving:
            print(f"预检未通过，未下发任何运动：{exc}")
            return 2
        print(f"中止：{exc!r}，发送 stop_task(at_once=True)")
        try:
            kernel.stop_task(at_once=True)
        except Exception as stop_exc:  # noqa: BLE001
            print(f"stop_task 失败：{stop_exc!r}")
        return 2
    finally:
        if records:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            with args.output.open("a", encoding="utf-8") as handle:
                for record in records:
                    handle.write(json.dumps(record, ensure_ascii=False) + "\n")
        print("结束状态：", status_summary(arm))
        arm.disconnect()

    passed = sum(r["pass"] for r in records)
    print(f"结果：{passed}/{len(records)} 段通过，记录 {args.output}")
    return 0 if passed == len(records) else 1


if __name__ == "__main__":
    sys.exit(main())
