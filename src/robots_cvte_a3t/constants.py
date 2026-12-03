"""A3-T 关节与夹爪常量，是本包、脚本和示例共用的唯一来源。

来源：
- 关节名、顺序、限位（rad）：厂商 URDF ``assets/urdf/carm_a3t.urdf``。
- 产品手册限位（deg）：《智能柔性机械臂 A3-T 产品手册 V0.6》，只作对照，见 ``docs/joint_table.md``。
- 夹爪：URDF 单指行程 0–0.037 m，两指联动；Forge 侧统一用两指总开口（m）。
- HOME：现场常用初始位姿 ``[0, 90, -60, 55, 0, 0]``（deg）。
- 现场安全范围：2026-11-26 按 A3T 现场环境确认，见 ``SAFE_LIMITS_DEG``。
"""

from __future__ import annotations

import math

ROBOT_NAME = "cvte_a3t"

ARM_JOINTS: tuple[str, ...] = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
GRIPPER_JOINT = "gripper"
ALL_JOINTS: tuple[str, ...] = ARM_JOINTS + (GRIPPER_JOINT,)
FINGER_JOINTS: tuple[str, str] = ("gripper_right_joint", "gripper_left_joint")

# URDF 限位（rad）。J2 下限和 J3 上限恰好是 0，所以零位在限位边界上。
JOINT_LIMITS: dict[str, tuple[float, float]] = {
    "joint1": (-2.9671, 2.9671),
    "joint2": (0.0, 3.1416),
    "joint3": (-3.1416, 0.0),
    "joint4": (-1.5708, 1.5708),
    "joint5": (-1.6581, 1.6581),
    "joint6": (-2.8274, 2.8274),
}

# 产品手册 V0.6 的关节范围（deg），只用于对照；J4、J5 与 URDF 不一致，待控制器读数确认。
MANUAL_LIMITS_DEG: dict[str, tuple[float, float]] = {
    "joint1": (-170.0, 170.0),
    "joint2": (0.0, 180.0),
    "joint3": (-180.0, 0.0),
    "joint4": (-153.0, 153.0),
    "joint5": (-95.0, 95.0),
    "joint6": (-162.0, 162.0),
}

FINGER_STROKE = 0.037  # 单指行程（m），URDF
GRIPPER_LIMITS: tuple[float, float] = (0.0, 2 * FINGER_STROKE)  # 两指总开口（m）

HOME_DEG: tuple[float, ...] = (0.0, 90.0, -60.0, 55.0, 0.0, 0.0)
HOME: tuple[float, ...] = tuple(math.radians(v) for v in HOME_DEG)

# 现场安全范围（deg）。2026-11-26 按 A3T 现场环境（台面、分拣纸箱、相邻臂）收窄，
# 真机第 8 项在这个范围内逐关节走过最小、最大、归零（103、104 各 20/20）。
# 三处共用：
# - 真机 sweep（examples/01_sdk_tests/joint_range_sweep.py）；
# - 仿真 sweep 和稳定性检查；
# - 驱动的默认命令范围（DriverConfig.safe_limits，可在配置中改写）。
# 范围是每个关节单独确认的；多个关节同时取极值的组合只在仿真中做过碰撞检查（台面和自碰撞）。
# 换安装位置或周边环境后，需要重新确认。
SAFE_LIMITS_DEG: dict[str, tuple[float, float]] = {
    "joint1": (-30.0, 30.0),
    "joint2": (75.0, 95.0),
    "joint3": (-90.0, -55.0),
    "joint4": (20.0, 85.0),  # 控制器上限 90°，留出约 0.05 rad 余量
    "joint5": (-60.0, 60.0),
    "joint6": (-90.0, 90.0),
}
SAFE_LIMITS: dict[str, tuple[float, float]] = {
    name: (math.radians(lo), math.radians(hi)) for name, (lo, hi) in SAFE_LIMITS_DEG.items()
}

# lerobot-a3 项目（现场遥操采数据）实际在用的设置，供仿真 sweep 参考：
# - 关节行程（deg），来自 A3-T 产品手册，J5 取 ±90（留余量）。J4 手册写 ±153，控制器实际只到 ±90；
LEROBOT_A3_JOINT_LIMITS_DEG: dict[str, tuple[float, float]] = {
    "joint1": (-170.0, 170.0),
    "joint2": (0.0, 180.0),
    "joint3": (-180.0, 0.0),
    "joint4": (-153.0, 153.0),
    "joint5": (-90.0, 90.0),
    "joint6": (-162.0, 162.0),
}
# - 工作面最低点：2026-09-09 现场把从臂 104 摆到工作面最低可用位置时读出的法兰 z（m，底座坐标系），
#   夹爪还伸在它下面；lerobot-a3 遥操的末端高度限位以它为基准，默认再留 0.010 m 余量。
WORK_SURFACE_FLANGE_Z = 0.1565
WORK_SURFACE_MARGIN = 0.010

# 仿真逐关节 sweep 的范围（deg），由 scripts/derive_sim_sweep_range.py 推导：
# 在 lerobot-a3 关节行程与控制器限位（内缩 0.05 rad）的交集内，从 HOME 单关节往外走，
# 法兰不低于工作面最低点 + 余量、仿真不碰撞；因碰撞或工作面停下的一侧再让 2°。
# J2 上限 120° 时夹爪最低点离工作面约 2.6 cm。
# 只用于仿真：仿真里没有相邻臂、纸箱，真机自动动作仍用 SAFE_LIMITS_DEG。
SIM_SWEEP_LIMITS_DEG: dict[str, tuple[float, float]] = {
    "joint1": (-167.0, 167.0),  # 关节行程
    "joint2": (3.0, 120.0),  # 下：关节行程；上：法兰到工作面
    "joint3": (-177.0, -30.0),  # 下：关节行程；上：夹爪碰底座
    "joint4": (-87.0, 87.0),  # 控制器限位 ±90
    "joint5": (-80.0, 90.0),  # 下：腕部连杆互碰；上：lerobot-a3 行程 ±90
    "joint6": (-159.0, 159.0),  # 关节行程
}
SIM_SWEEP_LIMITS: dict[str, tuple[float, float]] = {
    name: (math.radians(lo), math.radians(hi)) for name, (lo, hi) in SIM_SWEEP_LIMITS_DEG.items()
}
