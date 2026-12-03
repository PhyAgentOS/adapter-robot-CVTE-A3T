"""仿真碰撞检查：列出 MuJoCo 模型当前的接触，仿真测试据此判定"出现接触即失败"。

模型（scripts/urdf_to_mjcf.py 生成）已排除两类正常接触：
- base_link 与 link1：相邻连杆，网格凸包在安装面处重叠，不是真实碰撞；
- 两个手指之间：夹爪闭合时两指本来就会接触。
因此这里列出的任何接触，都是臂对台面（底座安装面）或不相邻连杆之间的碰撞。

碰撞几何用网格凸包，比真实外形略大，结果偏保守。
仿真里没有分拣纸箱、相邻臂和腕部相机，这些仍靠现场安全范围保证。

本模块不在导入时依赖 mujoco，驱动包不需要安装仿真依赖。
"""

from __future__ import annotations

from collections.abc import Sequence
from typing import Any

from .constants import ARM_JOINTS, FINGER_JOINTS

Contact = tuple[str, str, float]  # (body1, body2, dist)；dist < 0 为穿透深度（m）


def contacts(model: Any, data: Any) -> list[Contact]:
    """data 中当前的全部接触。"""
    out: list[Contact] = []
    for k in range(data.ncon):
        contact = data.contact[k]
        geom1, geom2 = int(contact.geom[0]), int(contact.geom[1])
        body1 = model.body(int(model.geom_bodyid[geom1])).name
        body2 = model.body(int(model.geom_bodyid[geom2])).name
        out.append((body1, body2, float(contact.dist)))
    return out


def pose_contacts(model: Any, data: Any, arm: Sequence[float], gripper: float = 0.0) -> list[Contact]:
    """把模型摆到给定姿态（6 个关节 rad + 夹爪总开口 m），只算运动学和碰撞，不做动力学步进。"""
    import mujoco

    for name, value in zip(ARM_JOINTS, arm):
        data.qpos[model.jnt_qposadr[model.joint(name).id]] = value
    for finger in FINGER_JOINTS:
        data.qpos[model.jnt_qposadr[model.joint(finger).id]] = gripper / 2.0
    mujoco.mj_forward(model, data)
    return contacts(model, data)


def summarize(found: Sequence[Contact]) -> list[dict]:
    """按 body 对合并，保留最深穿透，便于写进 JSONL。"""
    worst: dict[tuple[str, str], float] = {}
    for body1, body2, dist in found:
        key = tuple(sorted((body1, body2)))
        worst[key] = min(dist, worst.get(key, 0.0))
    return [{"bodies": list(key), "min_dist_m": round(dist, 4)} for key, dist in sorted(worst.items())]
