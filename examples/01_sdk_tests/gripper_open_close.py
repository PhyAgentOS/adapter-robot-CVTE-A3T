#!/usr/bin/env python3
"""SDK 最小测试：夹爪控制（验收第 5 项）。

默认只打印计划；加 --execute 才会动夹爪。只动夹爪，机械臂关节不动。

流程：
- 每轮依次：张开 --open → 闭合 0 → 半开 --half；
- 每个目标等读数稳定后记录，判据 |实测 - 目标| ≤ 2 mm；
- 共 --cycles 轮；
- 结束后回到测试前的开口。

单位：两指间距，米，与控制器末端配置 0–0.077 m 一致。
夹爪必须空载，不要夹任何东西。
运动前要求 fsm_state=POSITION、servo=1、无报错，且夹爪已连接。
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from datetime import datetime
from pathlib import Path

from _sdk_common import NotReady, connect, require_ready, status_summary

TOL = 0.002  # m


def wait_stable(arm, timeout: float = 4.0) -> float:
    """等待夹爪读数稳定（0.3 s 内变化 < 0.3 mm），返回读数。"""
    last = arm.get_gripper_pos()
    stable_since = time.monotonic()
    deadline = time.monotonic() + timeout
    time.sleep(0.2)
    while time.monotonic() < deadline:
        now_pos = arm.get_gripper_pos()
        if abs(now_pos - last) > 0.0003:
            last, stable_since = now_pos, time.monotonic()
        elif time.monotonic() - stable_since >= 0.3:
            break
        time.sleep(0.02)
    return float(arm.get_gripper_pos())


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--ip", required=True)
    parser.add_argument("--open", type=float, default=0.06, help="张开目标 m")
    parser.add_argument("--half", type=float, default=0.03, help="半开目标 m")
    parser.add_argument("--tau", type=float, default=10.0, help="夹爪力矩上限（SDK 默认 10）")
    parser.add_argument("--cycles", type=int, default=3)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--output", type=Path, default=Path("validation_output/gripper_open_close.jsonl"))
    args = parser.parse_args(argv)
    if not 0.0 < args.half < args.open <= 0.077:
        parser.error("需要 0 < half < open ≤ 0.077 m")

    arm, kernel = connect(args.ip)
    records: list[dict] = []
    moving = False  # 只有开始下发命令后，出错才需要 stop_task
    try:
        summary = require_ready(arm)
        if not arm.get_eeff_connect() or arm.get_eeff_type() != "gripper":
            raise NotReady(f"夹爪未连接（type={arm.get_eeff_type()}）")
        initial = float(arm.get_gripper_pos())
        sequence = [("open", args.open), ("close", 0.0), ("half", args.half)] * args.cycles
        print(f"{args.ip} {summary}")
        print(f"当前开口 {initial * 1000:.1f} mm；计划 {args.cycles} 轮 张开 {args.open * 1000:.0f} -> 闭合 0 -> 半开 {args.half * 1000:.0f} mm，最后回到 {initial * 1000:.1f} mm")
        if not args.execute:
            print("未加 --execute，只打印计划，夹爪未运动。")
            return 0
        moving = True
        for step, (label, target) in enumerate(sequence, start=1):
            t0 = time.monotonic()
            if arm.set_gripper(target, args.tau) != 1:
                raise NotReady(f"set_gripper({target}) 未被控制器接受")
            actual = wait_stable(arm)
            record = {
                "ip": args.ip,
                "step": step,
                "label": label,
                "target_m": target,
                "actual_m": round(actual, 5),
                "error_mm": round((actual - target) * 1000, 2),
                "elapsed_s": round(time.monotonic() - t0, 2),
            }
            record["pass"] = abs(actual - target) <= TOL
            records.append(record)
            print(f"  {step:2d} {label:5s} 目标 {target * 1000:5.1f} mm -> 实测 {actual * 1000:5.1f} mm {'OK' if record['pass'] else 'FAIL'}")
        arm.set_gripper(max(initial, 0.0), args.tau)
        wait_stable(arm)
    except (KeyboardInterrupt, Exception) as exc:  # noqa: BLE001
        if not moving:
            print(f"预检未通过，未下发任何命令：{exc}")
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
        print("结束状态：", status_summary(arm), f"夹爪 {arm.get_gripper_pos() * 1000:.1f} mm")
        arm.disconnect()
    passed = sum(r["pass"] for r in records)
    print(f"结果：{passed}/{len(records)} 通过，记录 {args.output}")
    return 0 if records and passed == len(records) else 1


if __name__ == "__main__":
    sys.exit(main())
