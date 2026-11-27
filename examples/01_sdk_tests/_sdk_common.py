"""01_sdk_tests 共用的连接与安全检查。只依赖厂商 pycarm（包名 carm）。"""

from __future__ import annotations

import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from robots_cvte_a3t.constants import ARM_JOINTS, JOINT_LIMITS  # noqa: E402

LIMIT_INSET = 0.05  # rad：运动目标必须离控制器限位至少这么远


class NotReady(RuntimeError):
    """控制器状态不满足运动测试前提。"""


def connect(ip: str, timeout: float = 3.0):
    """连接控制器并等待首帧状态；返回 (wrapper, kernel)。"""
    from carm import CArmSingleCol

    arm = CArmSingleCol(server_ip=ip)
    if arm.connect(server_ip=ip, port=8090, timeout=timeout) != 1:
        raise NotReady(f"{ip} 连接失败")
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        q = arm.get_joint_pos()
        if q and len(q) == len(ARM_JOINTS):
            return arm, arm._impl  # noqa: SLF001
        time.sleep(0.05)
    arm.disconnect()
    raise NotReady(f"{ip} 未收到关节状态")


def status_summary(arm) -> dict:
    status = arm.get_status() or {}
    return {key: status.get(key) for key in ("arm_name", "fsm_state", "servo", "state", "motion_state", "vel_per", "tool")}


def require_ready(arm) -> dict:
    """运动前检查：POSITION 模式、伺服使能、无错误。返回状态摘要。"""
    summary = status_summary(arm)
    problems = []
    if summary["fsm_state"] != "POSITION":
        problems.append(f"fsm_state={summary['fsm_state']}（需要 POSITION）")
    if summary["servo"] != 1:
        problems.append(f"servo={summary['servo']}（需要 1）")
    if summary["state"] not in (0, None):
        problems.append(f"state={summary['state']}（控制器报错）")
    if problems:
        raise NotReady("；".join(problems))
    return summary


def controller_limits(arm) -> list[tuple[float, float]]:
    params = arm.get_config() or {}
    lower = params.get("limit_lower") or [JOINT_LIMITS[j][0] for j in ARM_JOINTS]
    upper = params.get("limit_upper") or [JOINT_LIMITS[j][1] for j in ARM_JOINTS]
    return [(float(lo), float(hi)) for lo, hi in zip(lower[: len(ARM_JOINTS)], upper[: len(ARM_JOINTS)])]


def mean_joint_pos(arm, seconds: float = 0.3) -> list[float]:
    """短时间平均，去掉编码器量化抖动。"""
    samples = []
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        q = arm.get_joint_pos()
        if q and len(q) == len(ARM_JOINTS):
            samples.append(list(q))
        time.sleep(0.02)
    return [sum(col) / len(col) for col in zip(*samples)]
