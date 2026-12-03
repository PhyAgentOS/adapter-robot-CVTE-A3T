"""配置、URDF 与仿真资产的一致性测试（不接硬件）。"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from robots_cvte_a3t.config import DriverConfig, load_config
from robots_cvte_a3t.constants import ARM_JOINTS, FINGER_JOINTS, JOINT_LIMITS, SAFE_LIMITS, SAFE_LIMITS_DEG
from robots_cvte_a3t.urdf_fk import UrdfModel

ROOT = Path(__file__).resolve().parents[1]
URDF = ROOT / "assets" / "urdf" / "carm_a3t.urdf"
SCENE = ROOT / "assets" / "mjcf" / "scene.xml"


def test_example_config_loads():
    config = load_config(ROOT / "config" / "robot.example.yaml")
    assert config.role == "follower" and config.control_mode == "keep"
    assert config.safe_limits == "site"
    assert config.resolved_safe_limits() == SAFE_LIMITS


@pytest.mark.parametrize(
    "kwargs",
    [
        {"role": "leader"},
        {"control_mode": "teach"},
        {"role": "master", "control_mode": "mit"},
        {"role": "master", "control_mode": "position"},
        {"control_mode": "teach"},  # 从臂不能进拖动模式
        {"rate_hz": 0},
        {"max_joint_speed": 5.0},
        {"safe_limits": "none"},
        {"safe_limits": False},
        {"safe_limits": {"joint7": [0, 1]}},
        {"safe_limits": {"joint1": [10, -10]}},
        {"safe_limits": {"joint1": [0]}},
        {"safe_limits": {"joint1": ["a", 1]}},
        {"safe_limits": {"joint1": [float("nan"), 1]}},
    ],
)
def test_invalid_config_rejected(kwargs):
    with pytest.raises(ValueError):
        DriverConfig(**kwargs)


def test_safe_limits_options():
    assert DriverConfig(safe_limits="controller").resolved_safe_limits() is None
    custom = DriverConfig(safe_limits={"joint1": [-10, 10]}).resolved_safe_limits()
    assert custom["joint1"] == pytest.approx((math.radians(-10), math.radians(10)))
    assert custom["joint2"] == SAFE_LIMITS["joint2"]  # 没写的关节沿用 site


def test_safe_limits_inside_controller_limits_with_margin():
    for name, (lo, hi) in SAFE_LIMITS.items():
        assert JOINT_LIMITS[name][0] + 0.05 <= lo < hi <= JOINT_LIMITS[name][1] - 0.05, name
    assert set(SAFE_LIMITS) == set(SAFE_LIMITS_DEG) == set(ARM_JOINTS)


def test_unknown_config_key_rejected(tmp_path):
    path = tmp_path / "robot.yaml"
    path.write_text("robot:\n  ip: 1.2.3.4\n  speed_level: 10\n", encoding="utf-8")
    with pytest.raises(ValueError, match="未知配置项"):
        load_config(path)


@pytest.mark.skipif(not URDF.exists(), reason="厂商 URDF 未放入 assets/urdf（授权确认前不入库）")
def test_urdf_limits_match_constants():
    model = UrdfModel(URDF)
    for name in ARM_JOINTS:
        joint = model.joints[name]
        assert (joint.lower, joint.upper) == JOINT_LIMITS[name]
    assert model.joints[FINGER_JOINTS[1]].mimic == (FINGER_JOINTS[0], 1.0, 0.0)


@pytest.mark.skipif(not URDF.exists(), reason="厂商 URDF 未放入 assets/urdf")
def test_urdf_fk_zero_pose_geometry():
    poses = UrdfModel(URDF).link_poses({})
    assert poses["link1"][:3, 3] == pytest.approx([0.0, 0.0, 0.157])
    assert poses["link3"][:3, 3] == pytest.approx([-0.35, 0.0, 0.157], abs=1e-4)


def test_mjcf_matches_urdf():
    mujoco = pytest.importorskip("mujoco")
    if not (SCENE.exists() and URDF.exists()):
        pytest.skip("仿真模型或 URDF 不在仓库中")
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    names = [model.joint(i).name for i in range(model.njnt)]
    assert names == list(ARM_JOINTS) + list(FINGER_JOINTS)
    assert [model.actuator(i).name for i in range(model.nu)] == list(ARM_JOINTS) + ["gripper"]
    for name in ARM_JOINTS:
        assert np.allclose(model.jnt_range[model.joint(name).id], JOINT_LIMITS[name])
