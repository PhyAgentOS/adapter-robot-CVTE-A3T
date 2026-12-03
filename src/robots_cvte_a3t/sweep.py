"""逐关节最小/最大/归零 sweep 的航点，真机（第 8 项）和仿真（第 7 项）共用同一份计划。

流程：
1. 回到 HOME；
2. 每个关节依次走 最小 -> 最大 -> 归零，其余关节保持 HOME；
   - 0° 在安全范围内的关节（J1、J5、J6），"归零"就是回到 0°；
   - 0° 不在安全范围内的关节（J2、J3、J4），"归零"改为回到 HOME 参考位（reference=home）。

真机脚本在最后加一段"回到测前姿态"；仿真在最后加夹爪开合。
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

from .constants import ARM_JOINTS, HOME, SAFE_LIMITS


@dataclass(frozen=True)
class Waypoint:
    joint: str  # 关节名；回 HOME 一段为 "all"
    waypoint: str  # home / min / max / zero
    target: tuple[float, ...]  # 6 个关节的目标（rad）
    reference: str | None = None  # 只用于 zero：zero 表示 0°，home 表示 HOME 参考位


def zero_reference(name: str, limits: dict[str, tuple[float, float]] = SAFE_LIMITS) -> tuple[float, str]:
    """返回该关节"归零"航点的目标值和参考类型。"""
    lo, hi = limits[name]
    if lo <= 0.0 <= hi:
        return 0.0, "zero"
    return HOME[ARM_JOINTS.index(name)], "home"


def range_sweep_plan(limits: dict[str, tuple[float, float]] = SAFE_LIMITS) -> list[Waypoint]:
    """HOME + 6 个关节 × (min, max, zero)。

    某关节"归零"后若不在 HOME（0° 在范围内且 HOME 不为 0，例如仿真范围的 J4），再补一段回 HOME，
    保证每段都只动一个关节。现场安全范围下所有"归零"都落在 HOME，计划仍是 19 段。
    """
    plan = [Waypoint("all", "home", tuple(HOME))]
    for index, name in enumerate(ARM_JOINTS):
        lo, hi = limits[name]
        zero, reference = zero_reference(name, limits)
        for waypoint, value in (("min", lo), ("max", hi), ("zero", zero)):
            target = list(HOME)
            target[index] = value
            plan.append(Waypoint(name, waypoint, tuple(target), reference if waypoint == "zero" else None))
        if abs(zero - HOME[index]) > 1e-9:
            plan.append(Waypoint(name, "home", tuple(HOME)))
    return plan


def segment_duration(start: Sequence[float], target: Sequence[float], speed_deg: float = 10.0, min_s: float = 3.0) -> float:
    """按最大关节角变化和平均角速度上限算一段运动的时长（s），不少于 min_s。"""
    delta = max(abs(math.degrees(t - s)) for s, t in zip(start, target))
    return round(max(min_s, delta / speed_deg), 1)


def smoothstep(s: float) -> float:
    """0..1 上的三次平滑插值，起止速度为 0。"""
    s = min(1.0, max(0.0, s))
    return s * s * (3.0 - 2.0 * s)
