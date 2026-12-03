#!/usr/bin/env python3
"""推导仿真逐关节 sweep 的范围：按 lerobot-a3 的关节行程尽量往外走，但不低于工作面、不碰撞。

依据（lerobot-a3 项目，现场遥操采数据在用的设置）：
- 关节行程 A3T_JOINT_LOWER / UPPER（deg）：J1 ±170、J2 0~180、J3 -180~0、J4 ±153、J5 ±90、J6 ±162；
  再与控制器限位（与 URDF 相同）内缩 0.05 rad 取交集，所以 J4 实际是 ±90 内缩；
- 工作面最低点 A3T_Z_FLOOR = 0.1565 m：2026-09-09 把从臂 104 摆到工作面最低可用位置时读出的法兰 z
  （底座坐标系），夹爪还伸在它下面；再加 lerobot-a3 默认余量 z_margin = 0.010 m。

方法：其余关节保持 HOME，每个关节从 HOME 出发按 0.5° 一步分别往两侧走，每一步检查：
- 法兰 z ≥ 0.1565 + 0.010 m；
- 仿真模型里没有任何接触（臂对地面、不相邻连杆之间，夹爪闭合和全开各查一次）。
第一个不满足的点之前的那一步就是这一侧的极限。因碰撞或工作面而停下的一侧，再往 HOME 方向让 2°，
给仿真动态运动的少量超调留余量；因关节行程而停下的一侧不让。最后向 HOME 方向取整到整度数。

用法（仓库根目录）：
    python scripts/derive_sim_sweep_range.py
结果填入 src/robots_cvte_a3t/constants.py 的 SIM_SWEEP_LIMITS_DEG，tests/test_sweep_and_sim.py 会复查。
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import mujoco

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from robots_cvte_a3t.constants import (  # noqa: E402
    ARM_JOINTS,
    GRIPPER_LIMITS,
    HOME,
    JOINT_LIMITS,
    LEROBOT_A3_JOINT_LIMITS_DEG,
    WORK_SURFACE_FLANGE_Z,
    WORK_SURFACE_MARGIN,
)
from robots_cvte_a3t.sim_check import pose_contacts  # noqa: E402

SCENE = ROOT / "assets" / "mjcf" / "scene.xml"
LIMIT_MARGIN = 0.05  # rad，与驱动 limit_margin 默认值相同
STEP_DEG = 0.5
BUFFER_DEG = 2.0  # 碰撞、工作面一侧额外让出的角度


def bounds(name: str) -> tuple[float, float]:
    lo_l, hi_l = (math.radians(v) for v in LEROBOT_A3_JOINT_LIMITS_DEG[name])
    lo_c, hi_c = JOINT_LIMITS[name]
    return max(lo_l, lo_c + LIMIT_MARGIN), min(hi_l, hi_c - LIMIT_MARGIN)


def check(model, data, q) -> tuple[bool, float, str]:
    """返回 (是否可行, 法兰 z, 不可行原因)。"""
    flange = model.site("flange").id
    for gripper in (GRIPPER_LIMITS[0], GRIPPER_LIMITS[1]):
        found = pose_contacts(model, data, q, gripper)
        if found:
            pairs = sorted({"-".join(sorted((a, b))) for a, b, _ in found})
            return False, float(data.site_xpos[flange][2]), "碰撞 " + ",".join(pairs)
    z = float(data.site_xpos[flange][2])
    if z < WORK_SURFACE_FLANGE_Z + WORK_SURFACE_MARGIN:
        return False, z, f"法兰 z={z:.3f} m 低于工作面"
    return True, z, ""


def main() -> int:
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    ok, z_home, why = check(model, data, list(HOME))
    print(f"HOME 法兰 z = {z_home:.3f} m {'可行' if ok else why}")
    result: dict[str, tuple[int, int]] = {}
    for index, name in enumerate(ARM_JOINTS):
        lo_b, hi_b = bounds(name)
        sides = {}
        for direction, bound in ((-1, lo_b), (+1, hi_b)):
            last, reason, z_last = HOME[index], f"到达关节行程 {math.degrees(bound):.1f}°", z_home
            hit_constraint = False
            value = HOME[index]
            while True:
                value_next = value + direction * math.radians(STEP_DEG)
                if (value_next - bound) * direction > 0:
                    value_next = bound
                q = list(HOME)
                q[index] = value_next
                ok, z, why = check(model, data, q)
                if not ok:
                    reason = why
                    hit_constraint = True
                    break
                last, z_last = value_next, z
                if value_next == bound:
                    break
                value = value_next
            if hit_constraint:
                last -= direction * math.radians(BUFFER_DEG)
                reason += f"，再让 {BUFFER_DEG:.0f}°"
            sides[direction] = (last, reason, z_last)
        lo_deg = math.ceil(math.degrees(sides[-1][0]) - 1e-9)
        hi_deg = math.floor(math.degrees(sides[+1][0]) + 1e-9)
        result[name] = (lo_deg, hi_deg)
        print(
            f"{name}: {lo_deg:5d} ~ {hi_deg:4d} deg | 下限侧止于：{sides[-1][1]}（法兰 z {sides[-1][2]:.3f}）"
            f" | 上限侧止于：{sides[+1][1]}（法兰 z {sides[+1][2]:.3f}）"
        )
    print("SIM_SWEEP_LIMITS_DEG =", {k: v for k, v in result.items()})
    return 0


if __name__ == "__main__":
    sys.exit(main())
