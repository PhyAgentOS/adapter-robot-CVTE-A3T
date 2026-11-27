"""A3-T 驱动配置：从 YAML 读取，字段说明见 config/robot.example.yaml。"""

from __future__ import annotations

import math
from dataclasses import dataclass, fields
from pathlib import Path
from typing import Any

import yaml

from .constants import ARM_JOINTS, SAFE_LIMITS

ROLES = ("follower", "master")
# teach = 拖动示教模式（set_control_mode(3)），生效后控制器广播的 fsm_state 为 CURRENT
CONTROL_MODES: dict[str, int | None] = {"keep": None, "position": 1, "mit": 2, "teach": 3}
ROLE_MODES: dict[str, tuple[str, ...]] = {"follower": ("keep", "position", "mit"), "master": ("keep", "teach")}
FSM_NAMES: dict[int, str] = {0: "IDLE", 1: "POSITION", 2: "MIT", 3: "CURRENT", 4: "PF"}


@dataclass
class DriverConfig:
    ip: str = "10.42.0.104"
    port: int = 8090
    role: str = "follower"
    connect_timeout: float = 3.0
    # keep：不改控制器的控制模式（持久设置）。其余选项连接时切换、断开时恢复原模式：
    # - 从臂：position / mit；
    # - 主臂：teach（拖动模式，人手可直接拖动主臂；与 lerobot-a3 主臂遥操的做法一致）
    control_mode: str = "keep"
    rate_hz: float = 50.0  # 跟踪流下发频率
    max_joint_speed: float = 2.0  # rad/s，正常跟随时目标的最大变化速率
    approach_speed: float = 0.3  # rad/s，首次命令或目标大跳变时的逼近速率
    approach_trigger: float = 0.2  # rad，目标与当前下发值相差超过它就进入逼近
    approach_tolerance: float = 0.02  # rad，逼近收敛阈值
    # False（默认）：任何时候目标与下发值相差超过 approach_trigger 都重新逼近（防程序发来的大跳）；
    # True：只在启动对齐时逼近一次，之后按 max_joint_speed 跟随（同构遥操用，与 lerobot-a3 的 approach_on_start 相同）
    approach_once: bool = False
    limit_margin: float = 0.05  # rad，在控制器限位基础上的内缩
    # 现场安全范围，命令先裁到这里（与"控制器限位 - limit_margin"取交集）：
    # - "site"：constants.SAFE_LIMITS_DEG（默认，2026-11-26 现场确认）；
    # - "controller"：不另加范围，只用控制器限位；
    # - {joint: [下限, 上限]}（deg）：改写部分关节，没写的关节沿用 site。
    safe_limits: str | dict[str, Any] = "site"
    gripper_max: float | None = None  # m，两指总开口上限；None 时取控制器末端配置
    gripper_tau: float = 10.0  # N，MIT 模式下 set_eeff 的夹爪力
    gripper_send_hz: float = 20.0  # MIT 模式下夹爪命令最高频率
    gripper_deadband: float = 0.0005  # m，MIT 模式下夹爪变化小于它不下发

    def __post_init__(self) -> None:
        if self.role not in ROLES:
            raise ValueError(f"role 必须是 {ROLES} 之一，实际 {self.role!r}")
        if self.control_mode not in ROLE_MODES[self.role]:
            raise ValueError(
                f"{self.role} 的 control_mode 必须是 {ROLE_MODES[self.role]} 之一，实际 {self.control_mode!r}"
            )
        if not 1.0 <= self.rate_hz <= 200.0:
            raise ValueError("rate_hz 必须在 [1, 200]")
        for name in ("max_joint_speed", "approach_speed", "approach_trigger", "approach_tolerance"):
            if getattr(self, name) <= 0:
                raise ValueError(f"{name} 必须为正")
        if self.max_joint_speed > 3.0:
            raise ValueError("max_joint_speed 不应超过 3 rad/s（硬件上限 J1/J2 4.2、J3–J6 3.1 rad/s）")
        if self.limit_margin < 0:
            raise ValueError("limit_margin 不能为负")
        resolve_safe_limits(self.safe_limits)  # 只做校验

    def resolved_safe_limits(self) -> dict[str, tuple[float, float]] | None:
        return resolve_safe_limits(self.safe_limits)


def resolve_safe_limits(value: Any) -> dict[str, tuple[float, float]] | None:
    """把 safe_limits 配置换算成各关节范围（rad）；"controller" 返回 None。"""
    if value == "controller":
        return None
    if value == "site":
        return dict(SAFE_LIMITS)
    if not isinstance(value, dict):
        raise ValueError("safe_limits 必须是 site、controller，或 {joint: [下限, 上限]}（deg）")
    unknown = set(value) - set(ARM_JOINTS)
    if unknown:
        raise ValueError(f"safe_limits 含未知关节：{sorted(unknown)}")
    limits = dict(SAFE_LIMITS)
    for name, pair in value.items():
        if not isinstance(pair, (list, tuple)) or len(pair) != 2:
            raise ValueError(f"safe_limits.{name} 必须是 [下限, 上限]（deg），实际 {pair!r}")
        try:
            lo, hi = float(pair[0]), float(pair[1])
        except (TypeError, ValueError) as exc:
            raise ValueError(f"safe_limits.{name} 必须是数值，实际 {pair!r}") from exc
        if not (math.isfinite(lo) and math.isfinite(hi)) or lo >= hi:
            raise ValueError(f"safe_limits.{name} 需要有限值且下限 < 上限，实际 {pair!r}")
        limits[name] = (math.radians(lo), math.radians(hi))
    return limits


def load_config(path: str | Path | None = None, **overrides: Any) -> DriverConfig:
    """读取 YAML（顶层键 robot），再用非 None 的 overrides 覆盖。"""
    data: dict[str, Any] = {}
    if path is not None:
        raw = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
        data = dict(raw.get("robot", raw))
    known = {f.name for f in fields(DriverConfig)}
    unknown = set(data) - known
    if unknown:
        raise ValueError(f"未知配置项：{sorted(unknown)}")
    data.update({k: v for k, v in overrides.items() if v is not None})
    return DriverConfig(**data)
