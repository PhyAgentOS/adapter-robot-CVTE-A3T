#!/usr/bin/env python3
"""把从臂低速移回 HOME [0, 90, -60, 55, 0, 0] deg，供 Dora 真机测试从统一起点开始。

做法与 joint_range_sweep.py 的第一段（回 HOME）完全相同：
- 预检：用 URDF 正运动学对直线插值路径逐点计算指尖高度（gripper_base 系 z=0.17 m），
  低于 --min-tip-z（默认 0.10 m）就拒绝执行；
- 平均速度 ≤ --speed（默认 10 deg/s），时长 ≥ 3 s，用 move_joint 的 PVT 模式同步执行；
- 任何异常或 Ctrl-C 都调用 stop_task(at_once=True) 停在原地，伺服保持使能；
- 不切换控制模式，不改速度、工具等持久设置。

默认只打印计划和预检结果；加 --execute 才会让臂运动。

用法：
    python move_home.py --ip 10.42.0.104
    python move_home.py --ip 10.42.0.104 --execute
"""

from __future__ import annotations

import argparse
import math
import sys
import time

from _sdk_common import ARM_JOINTS, LIMIT_INSET, ROOT, NotReady, connect, controller_limits, mean_joint_pos, require_ready, status_summary
from joint_range_sweep import POS_TOL, segment_min_z
from robots_cvte_a3t.constants import HOME
from robots_cvte_a3t.sweep import segment_duration
from robots_cvte_a3t.urdf_fk import UrdfModel


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--ip", required=True)
    parser.add_argument("--speed", type=float, default=10.0, help="平均角速度上限 deg/s")
    parser.add_argument("--min-tip-z", type=float, default=0.10, help="指尖离底座安装面的最低高度 m")
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args(argv)
    if not 0 < args.speed <= 15:
        parser.error("--speed 必须在 (0, 15] deg/s")

    model = UrdfModel(ROOT / "assets" / "urdf" / "carm_a3t.urdf")
    target = list(HOME)
    arm, kernel = connect(args.ip)
    moving = False
    try:
        summary = require_ready(arm)
        limits = controller_limits(arm)
        start = mean_joint_pos(arm)
        for k, (lo, hi) in enumerate(limits):
            if not lo + LIMIT_INSET <= target[k] <= hi - LIMIT_INSET:
                raise NotReady(f"HOME 的 {ARM_JOINTS[k]} 超出控制器限位内缩范围")
        duration = segment_duration(start, target, speed_deg=args.speed)
        lowest = segment_min_z(model, start, target)
        print(f"{args.ip} {summary}")
        print("当前姿态 (deg):", [round(math.degrees(v), 2) for v in start])
        print(f"计划：回 HOME，{duration:.1f} s，路径上指尖最低 {lowest:.3f} m（阈值 {args.min_tip_z} m）")
        if lowest < args.min_tip_z:
            raise NotReady("路径上指尖过低，拒绝执行")
        if not args.execute:
            print("未加 --execute，只打印计划，臂未运动。")
            return 0
        moving = True
        t0 = time.monotonic()
        if not kernel.move_joint(target, desire_time=duration, is_sync=True):
            raise NotReady("move_joint 未被控制器接受")
        time.sleep(0.3)
        actual = mean_joint_pos(arm)
        error = max(abs(a - t) for a, t in zip(actual, target))
        print(f"到达 HOME：最大误差 {error:.4f} rad，用时 {time.monotonic() - t0:.1f} s，{'OK' if error <= POS_TOL else 'FAIL'}")
        return 0 if error <= POS_TOL else 1
    except (KeyboardInterrupt, Exception) as exc:  # noqa: BLE001
        if not moving:
            print(f"未下发任何运动：{exc}")
            return 2
        print(f"中止：{exc!r}，发送 stop_task(at_once=True)")
        try:
            kernel.stop_task(at_once=True)
        except Exception as stop_exc:  # noqa: BLE001
            print(f"stop_task 失败：{stop_exc!r}")
        return 2
    finally:
        print("结束状态：", status_summary(arm))
        arm.disconnect()


if __name__ == "__main__":
    sys.exit(main())
