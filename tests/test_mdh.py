"""MDH 推导测试：MDH 正运动学必须与 URDF 正运动学一致。"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from robots_cvte_a3t.constants import ARM_JOINTS, JOINT_LIMITS
from robots_cvte_a3t.mdh import FLANGE_LINK, from_urdf
from robots_cvte_a3t.urdf_fk import UrdfModel

URDF = Path(__file__).resolve().parents[1] / "assets" / "urdf" / "carm_a3t.urdf"
pytestmark = pytest.mark.skipif(not URDF.exists(), reason="厂商 URDF 未放入 assets/urdf（授权确认前不入库）")


def test_mdh_matches_urdf_fk():
    model = from_urdf(URDF)
    urdf = UrdfModel(URDF)
    rng = np.random.default_rng(1)
    for _ in range(300):
        q = [rng.uniform(*JOINT_LIMITS[j]) for j in ARM_JOINTS]
        expected = urdf.link_poses(dict(zip(ARM_JOINTS, q)))[FLANGE_LINK]
        assert np.allclose(model.fk(q), expected, atol=1e-9)


def test_parallel_axes_have_zero_twist():
    rows = from_urdf(URDF).rows
    # J2、J3、J4 三轴平行：alpha_1、alpha_2 为 0（或 ±pi）
    for row in rows[2:4]:
        assert abs(np.sin(row.alpha)) < 1e-9
