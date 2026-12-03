"""sweep 计划（真机与仿真共用）和仿真碰撞检查的测试。仿真部分需要 mujoco 和厂商网格，缺少时跳过。"""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from robots_cvte_a3t.constants import (
    ARM_JOINTS,
    GRIPPER_LIMITS,
    HOME,
    JOINT_LIMITS,
    LEROBOT_A3_JOINT_LIMITS_DEG,
    SAFE_LIMITS,
    SIM_SWEEP_LIMITS,
    WORK_SURFACE_FLANGE_Z,
    WORK_SURFACE_MARGIN,
)
from robots_cvte_a3t.sweep import range_sweep_plan, segment_duration, smoothstep, zero_reference

ROOT = Path(__file__).resolve().parents[1]
SCENE = ROOT / "assets" / "mjcf" / "scene.xml"
MESHES = ROOT / "assets" / "meshes"


def test_plan_covers_every_joint_inside_safe_limits():
    plan = range_sweep_plan()
    assert len(plan) == 1 + 3 * len(ARM_JOINTS)
    assert plan[0].waypoint == "home" and plan[0].target == pytest.approx(HOME)
    for step in plan[1:]:
        index = ARM_JOINTS.index(step.joint)
        lo, hi = SAFE_LIMITS[step.joint]
        assert lo - 1e-12 <= step.target[index] <= hi + 1e-12
        others = [v for k, v in enumerate(step.target) if k != index]
        assert others == pytest.approx([v for k, v in enumerate(HOME) if k != index])
    assert [s.waypoint for s in plan[1:4]] == ["min", "max", "zero"]


def test_sim_sweep_limits_inside_lerobot_a3_and_controller_limits():
    for name, (lo, hi) in SIM_SWEEP_LIMITS.items():
        lo_l, hi_l = (math.radians(v) for v in LEROBOT_A3_JOINT_LIMITS_DEG[name])
        assert max(lo_l, JOINT_LIMITS[name][0] + 0.05) - 1e-9 <= lo < hi <= min(hi_l, JOINT_LIMITS[name][1] - 0.05) + 1e-9, name
        assert lo <= HOME[ARM_JOINTS.index(name)] <= hi, name


def test_work_plan_returns_home_after_a_zero_away_from_home():
    plan = range_sweep_plan(SIM_SWEEP_LIMITS)
    # J4 的 0° 在仿真范围内但 HOME 是 55°，"归零"后补一段回 HOME；其余关节不补
    assert [(s.joint, s.waypoint) for s in plan if s.waypoint == "home" and s.joint != "all"] == [("joint4", "home")]
    assert len(plan) == 1 + 3 * len(ARM_JOINTS) + 1
    for before, after in zip(plan, plan[1:]):
        moved = [k for k in range(len(ARM_JOINTS)) if abs(before.target[k] - after.target[k]) > 1e-9]
        assert len(moved) <= 1, (before, after)  # 每段只动一个关节


def test_zero_reference_uses_home_when_zero_is_outside_safe_limits():
    assert {name: zero_reference(name)[1] for name in ARM_JOINTS} == {
        "joint1": "zero",
        "joint2": "home",
        "joint3": "home",
        "joint4": "home",
        "joint5": "zero",
        "joint6": "zero",
    }


def test_segment_timing_matches_real_sweep_rules():
    home = list(HOME)
    moved = list(HOME)
    moved[0] = math.radians(60)
    assert segment_duration(home, moved) == 6.0  # 60° / 10 deg/s
    moved[0] = math.radians(5)
    assert segment_duration(home, moved) == 3.0  # 不少于 3 s
    assert smoothstep(0.0) == 0.0 and smoothstep(1.0) == 1.0 and smoothstep(0.5) == 0.5


@pytest.fixture(scope="module")
def sim():
    mujoco = pytest.importorskip("mujoco")
    if not (SCENE.exists() and MESHES.exists()):
        pytest.skip("仿真模型或厂商网格不在仓库中（授权确认前不入库）")
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    return model, mujoco.MjData(model)


def test_collisions_enabled_with_only_documented_excludes(sim):
    model, _ = sim
    for geom in range(model.ngeom):
        assert model.geom_contype[geom] != 0 and model.geom_conaffinity[geom] != 0
    pairs = {
        tuple(sorted((model.body(int(model.exclude_signature[k] >> 16)).name, model.body(int(model.exclude_signature[k] & 0xFFFF)).name)))
        for k in range(model.nexclude)
    }
    assert pairs == {("base_link", "link1"), ("gripper_left", "gripper_right")}


def test_home_and_safe_plan_are_collision_free(sim):
    from robots_cvte_a3t.sim_check import pose_contacts

    model, data = sim
    assert pose_contacts(model, data, HOME, 0.0) == []
    assert pose_contacts(model, data, HOME, GRIPPER_LIMITS[1]) == []
    for step in range_sweep_plan():
        assert pose_contacts(model, data, step.target, 0.0) == [], (step.joint, step.waypoint)


def test_work_plan_paths_stay_above_work_surface_and_collision_free(sim):
    """仿真 sweep 每段路径每 2° 取一点：夹爪闭合、全开都不碰撞，法兰不低于工作面最低点 + 余量。"""
    import numpy as np

    from robots_cvte_a3t.sim_check import pose_contacts

    model, data = sim
    flange = model.site("flange").id
    plan = range_sweep_plan(SIM_SWEEP_LIMITS)
    lowest = 9.0
    for before, after in zip(plan, plan[1:]):
        a, b = np.array(before.target), np.array(after.target)
        steps = max(2, int(np.degrees(np.abs(b - a).max()) / 2.0) + 1)
        for s in np.linspace(0.0, 1.0, steps):
            q = a + (b - a) * s
            for gripper in GRIPPER_LIMITS:
                assert pose_contacts(model, data, q, gripper) == [], (after.joint, after.waypoint, np.degrees(q).round(1))
            lowest = min(lowest, float(data.site_xpos[flange][2]))
    assert lowest >= WORK_SURFACE_FLANGE_Z + WORK_SURFACE_MARGIN
    assert lowest < WORK_SURFACE_FLANGE_Z + 0.05  # 确实下到了工作面附近（不再停在 HOME 高处）


def test_random_combined_poses_inside_safe_limits_are_collision_free(sim):
    """6 个关节同时在安全范围内随机取值（安全范围是逐关节确认的，这里补查组合姿态）。"""
    import numpy as np

    from robots_cvte_a3t.sim_check import pose_contacts

    model, data = sim
    rng = np.random.default_rng(0)
    for _ in range(2000):
        arm = [rng.uniform(*SAFE_LIMITS[name]) for name in ARM_JOINTS]
        gripper = rng.uniform(*GRIPPER_LIMITS)
        assert pose_contacts(model, data, arm, gripper) == [], [round(math.degrees(v), 1) for v in arm]


@pytest.mark.parametrize(
    ("joint", "value"),
    [
        ("joint2", JOINT_LIMITS["joint2"][1] - 0.05),  # 大臂前倾到底：前臂扎进台面
        ("joint3", 0.0),  # 小臂完全折叠：撞大臂和底座
        ("joint5", JOINT_LIMITS["joint5"][0] + 0.05),  # J5 负向到底：腕部连杆互碰
    ],
)
def test_full_range_extremes_are_detected_as_collisions(sim, joint, value):
    """旧版仿真 sweep 走的全限位姿态，现在都会被判为碰撞。"""
    from robots_cvte_a3t.sim_check import pose_contacts

    model, data = sim
    target = list(HOME)
    target[ARM_JOINTS.index(joint)] = value
    assert pose_contacts(model, data, target, 0.0)
