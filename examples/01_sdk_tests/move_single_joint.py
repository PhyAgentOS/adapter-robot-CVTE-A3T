#!/usr/bin/env python3
"""SDK 最小测试：安全下发单关节动作（验收第 4 项）。

默认只打印计划；加 --execute 才会让臂运动。

对每个选定关节：
1. 从当前姿态出发，只改这一个关节 +delta；
2. 用 move_joint 的 PVT 模式在 --duration 秒内平滑到达，同步等待；
3. 读回实测，检查：
   - 到位误差 ≤ 0.005 rad；
   - 实际转动方向与命令一致；
   - 其他关节没有被带动（≤ 0.003 rad）；
4. 回到起始姿态，再测下一个关节。

安全措施：
- 运动前要求 fsm_state=POSITION、servo=1、无报错；
- |delta| ≤ 0.1 rad，每段用时 ≥ 2 s；
- 目标必须离控制器限位 ≥ 0.05 rad；
- 任何异常或 Ctrl-C 都调用 stop_task(at_once=True) 立即停止当前任务，伺服保持使能，不会掉臂；
- 不切换控制模式，不修改速度、工具等持久设置。

用法：
    python move_single_joint.py --ip 10.42.0.104                 # 只看计划
    python move_single_joint.py --ip 10.42.0.104 --execute       # 6 个关节依次 +0.05 rad 再回原位
    python move_single_joint.py --ip 10.42.0.104 --joints 3 --delta -0.05 --execute
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from datetime import datetime
from pathlib import Path

from _sdk_common import (
    ARM_JOINTS,
    LIMIT_INSET,
    NotReady,
    connect,
    controller_limits,
    mean_joint_pos,
    require_ready,
    status_summary,
)

POS_TOL = 0.005  # rad
OTHERS_TOL = 0.003  # rad


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--ip", required=True)
    parser.add_argument("--joints", type=int, nargs="+", default=list(range(1, 7)), help="关节编号 1-6")
    parser.add_argument("--delta", type=float, default=0.05, help="单关节增量 rad，|delta| ≤ 0.1")
    parser.add_argument("--duration", type=float, default=3.0, help="每段运动用时 s，≥ 2")
    parser.add_argument("--execute", action="store_true", help="真正运动；不加只打印计划")
    parser.add_argument("--output", type=Path, default=Path("validation_output/move_single_joint.jsonl"))
    args = parser.parse_args(argv)
    if abs(args.delta) > 0.1 or args.delta == 0:
        parser.error("|delta| 必须在 (0, 0.1] rad")
    if args.duration < 2.0:
        parser.error("--duration 不能小于 2 s")

    arm, kernel = connect(args.ip)
    records: list[dict] = []
    moving = False  # 只有开始下发运动后，出错才需要 stop_task
    try:
        summary = require_ready(arm)
        limits = controller_limits(arm)
        start = mean_joint_pos(arm)
        print(f"{args.ip} {summary}")
        print("起始姿态 (deg):", [round(math.degrees(v), 2) for v in start])
        plan = []
        for number in args.joints:
            index = number - 1
            target = list(start)
            target[index] += args.delta
            lo, hi = limits[index]
            if not lo + LIMIT_INSET <= target[index] <= hi - LIMIT_INSET:
                raise NotReady(f"{ARM_JOINTS[index]} 目标 {target[index]:+.4f} 超出安全范围 [{lo + LIMIT_INSET:+.4f}, {hi - LIMIT_INSET:+.4f}]")
            plan.append((index, target))
            print(
                f"  计划 {ARM_JOINTS[index]}: {math.degrees(start[index]):+.2f}° -> {math.degrees(target[index]):+.2f}° "
                f"({math.degrees(args.delta):+.2f}°, {args.duration:.1f} s) -> 回原位"
            )
        if not args.execute:
            print("未加 --execute，只打印计划，臂未运动。")
            return 0

        moving = True
        for index, target in plan:
            name = ARM_JOINTS[index]
            before = mean_joint_pos(arm)
            t0 = time.monotonic()
            if not kernel.move_joint(target, desire_time=args.duration, is_sync=True):
                raise NotReady(f"{name} move_joint 未被控制器接受")
            time.sleep(0.3)
            after = mean_joint_pos(arm)
            moved = after[index] - before[index]
            others = max(abs(a - b) for k, (a, b) in enumerate(zip(after, before)) if k != index)
            record = {
                "ip": args.ip,
                "joint": name,
                "command_rad": round(args.delta, 6),
                "target_rad": round(target[index], 6),
                "actual_rad": round(after[index], 6),
                "error_rad": round(after[index] - target[index], 6),
                "moved_rad": round(moved, 6),
                "direction_ok": math.copysign(1, moved) == math.copysign(1, args.delta),
                "others_max_rad": round(others, 6),
                "elapsed_s": round(time.monotonic() - t0, 2),
            }
            record["pass"] = (
                abs(record["error_rad"]) <= POS_TOL and record["direction_ok"] and others <= OTHERS_TOL
            )
            print(
                f"  {name}: 实测 {moved:+.4f} rad（命令 {args.delta:+.4f}），误差 {record['error_rad']:+.4f}，"
                f"其他关节最大 {others:.4f}，{'OK' if record['pass'] else 'FAIL'}"
            )
            if not kernel.move_joint(start, desire_time=args.duration, is_sync=True):
                raise NotReady(f"{name} 回原位 move_joint 未被控制器接受")
            time.sleep(0.3)
            back = mean_joint_pos(arm)
            record["return_error_max_rad"] = round(max(abs(a - b) for a, b in zip(back, start)), 6)
            record["pass"] = record["pass"] and record["return_error_max_rad"] <= POS_TOL
            records.append(record)
            if not record["pass"]:
                print("  不通过，停止后续关节。")
                break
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
                    record["time"] = datetime.now().isoformat(timespec="seconds")
                    handle.write(json.dumps(record, ensure_ascii=False) + "\n")
        print("结束状态：", status_summary(arm))
        arm.disconnect()

    passed = sum(r["pass"] for r in records)
    print(f"结果：{passed}/{len(plan)} 通过，记录 {args.output}")
    return 0 if passed == len(plan) else 1


if __name__ == "__main__":
    sys.exit(main())
