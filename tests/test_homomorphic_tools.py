"""同构控制辅助节点与命令行参数的测试（不接硬件）。"""

from __future__ import annotations

import argparse
import importlib.util
import math
from pathlib import Path

import pytest

from robots_cvte_a3t.constants import ALL_JOINTS, JOINT_LIMITS

ROOT = Path(__file__).resolve().parents[1]
HOMOMORPHIC = ROOT / "examples" / "03_workflows" / "homomorphic_control"


def load_example(name: str):
    pytest.importorskip("dora")
    spec = importlib.util.spec_from_file_location(name, HOMOMORPHIC / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_safety_clip_follows_master_within_controller_limits():
    from forge_msgs import JointState

    clip = load_example("safety_clip")
    # 2026-11-27 第 4 步结束时主臂 101 的实际姿态：在控制器限位内，但 J2–J5 超出现场安全范围
    pose = [math.radians(v) for v in (-2.3, 56.9, -21.4, -7.9, -69.4, 15.4)] + [0.039]
    state = JointState(name=list(ALL_JOINTS), position=pose)

    out, clipped = clip.clip_state(state, clip.LIMITS["controller"])
    assert clipped == [] and out.position == pytest.approx(pose)

    out, clipped = clip.clip_state(state, clip.LIMITS["safe"])
    assert set(clipped) == {"joint2", "joint3", "joint4", "joint5"}

    out, clipped = clip.clip_state(JointState(name=["joint1"], position=[3.0]), clip.LIMITS["controller"])
    assert clipped == ["joint1"] and out.position[0] == pytest.approx(JOINT_LIMITS["joint1"][1] - 0.05)


def test_cli_options_reach_driver_config():
    from robots_cvte_a3t import main as cli

    args = argparse.Namespace(
        config=None, ip=None, role="follower", fake=True, control_mode=None, safe_limits="controller", max_joint_speed=1.0
    )
    driver = cli._build_driver(args)  # noqa: SLF001
    assert driver.config.safe_limits == "controller"
    assert driver.config.max_joint_speed == 1.0
