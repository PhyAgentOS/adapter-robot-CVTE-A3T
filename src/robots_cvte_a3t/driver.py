"""CVTE A3-T 的 Forge robot driver（厂商 SDK：pycarm，包名 carm）。

状态与命令（Forge 侧）：
- 关节：joint1 … joint6，单位 rad，顺序与控制器 joints[0..5] 一致（厂商 bind/joints_bind.json）；
- 夹爪：gripper，两指总开口，单位 m，与 SDK 的 set_gripper / eeff_pos 一致。

从臂（role=follower）控制方式：
- 后台线程按 rate_hz 持续调用 track_joint 下发当前目标。track_joint 是流式接口，单发一条臂不动；
- set_command 只更新目标（sparse：未列出的关节保持原目标）；
- 线程对目标限速：
  - 首次命令或目标与当前下发值相差超过 approach_trigger 时，按 approach_speed 逼近；
  - 收敛后按 max_joint_speed 跟随；
  - approach_once=True 时只在启动对齐时逼近一次，之后目标大跳也按 max_joint_speed 跟随（同构遥操）；
- 非有限值（NaN/Inf）整条拒收；
- 关节命令裁剪到"有效范围" = (控制器限位 - limit_margin) ∩ 现场安全范围（safe_limits，默认
  constants.SAFE_LIMITS_DEG）；
- 连接时若某关节已在有效范围外（例如臂停在范围外的姿态），驱动不会主动把它拉回边界：
  该关节只接受朝范围内的命令，范围外一侧的边界随目标收紧，回到范围内后恢复正常裁剪；
- 夹爪：
  - POSITION 模式随 track_joint 的 eeff_pos 下发；
  - MIT 模式控制器会忽略该字段，改用 set_eeff，并按 gripper_send_hz 限频、按 gripper_deadband 去抖。

主臂（role=master）不下发任何运动命令：
- control_mode=keep：不切换模式；
- control_mode=teach：连接后切到拖动模式（set_control_mode(3)，生效后状态显示 CURRENT），
  人手可以直接拖动主臂；断开时恢复原模式。做法与 lerobot-a3 的主臂遥操一致。
  主臂未使能或不在 POSITION / CURRENT 时拒绝连接，驱动不会自动使能。

安全约定：
- control_mode=keep 时不改控制器的持久设置；
- 切换模式前先 task_stop，切换后轮询确认；disconnect 时恢复原模式；
- 任何情况下都不下使能（下使能会掉臂）。
"""

from __future__ import annotations

import dataclasses
import logging
import math
import threading
import time
from collections.abc import Callable
from typing import Any

from forge_msgs import JointCommand, JointState
from forge_robot import ActuatorSpec, BaseRobotDriver, clip_and_validate_position_command

from .config import CONTROL_MODES, FSM_NAMES, DriverConfig
from .constants import ALL_JOINTS, ARM_JOINTS, GRIPPER_JOINT, GRIPPER_LIMITS, JOINT_LIMITS

logger = logging.getLogger(__name__)

N_ARM = len(ARM_JOINTS)
# 厂商手册：J1/J2 240°/s，J3–J6 180°/s；额定力矩 30/30/9/9/9/3 N·m
MAX_VELOCITY = (4.19, 4.19, 3.14, 3.14, 3.14, 3.14)
RATED_EFFORT = (30.0, 30.0, 9.0, 9.0, 9.0, 3.0)


def _default_sdk_factory(ip: str) -> Any:
    from carm import CArmSingleCol

    return CArmSingleCol(server_ip=ip)


class CvteA3tDriver(BaseRobotDriver):
    def __init__(
        self,
        config: DriverConfig,
        sdk_factory: Callable[[str], Any] | None = None,
        start_worker: bool = True,
    ) -> None:
        self.config = config
        self._sdk_factory = sdk_factory or _default_sdk_factory
        self._start_worker = start_worker
        self._arm: Any = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._worker: threading.Thread | None = None
        self._limits: list[tuple[float, float]] = []  # 有效范围（rad）：控制器限位内缩 ∩ 现场安全范围
        self._gripper_max = GRIPPER_LIMITS[1]
        self._specs: dict[str, ActuatorSpec] = {}  # 有效范围，对外报告
        self._filter_specs: dict[str, ActuatorSpec] = {}  # 只用于过滤关节名和裁剪夹爪；关节位置由 _clip_joint 处理
        self._outside: set[str] = set()  # 当前目标仍在有效范围外的关节
        self._target: list[float] = []
        self._cmd: list[float] = []
        self._gripper_target: float | None = None
        self._gripper_sent: tuple[float | None, float] = (None, 0.0)
        self._approaching = False
        self._synced = False  # 已与第一条命令对齐（approach_once 用）
        self._got_command = False
        self._original_mode: int | None = None
        self._mode_touched = False
        self._fsm: str | None = None
        self.stats = {"commands": 0, "rejected": 0, "clipped": 0, "cycles": 0, "errors": 0}

    # ------------------------------------------------------------------ 基本信息
    @property
    def joint_order(self) -> list[str]:
        return list(ALL_JOINTS)

    @property
    def is_follower(self) -> bool:
        return self.config.role == "follower"

    @property
    def specs(self) -> dict[str, ActuatorSpec]:
        return dict(self._specs)

    @property
    def safe_limits_source(self) -> str:
        value = self.config.safe_limits
        return value if isinstance(value, str) else "custom"

    @property
    def outside_safe(self) -> list[str]:
        """目标仍在有效范围外的关节（连接时就在范围外、还没回到范围内）。"""
        with self._lock:
            return [name for name in ARM_JOINTS if name in self._outside]

    # ------------------------------------------------------------------ 连接
    def connect(self) -> None:
        cfg = self.config
        arm = self._sdk_factory(cfg.ip)
        if arm.connect(server_ip=cfg.ip, port=cfg.port, timeout=cfg.connect_timeout) != 1:
            raise ConnectionError(f"连接 {cfg.ip}:{cfg.port} 失败")
        try:
            self._wait_first_state(arm)
            status = arm.get_status() or {}
            if status.get("state") not in (0, None):
                raise RuntimeError(f"{cfg.ip} 控制器报错 state={status.get('state')}，请先在现场排查")
            self._fsm = status.get("fsm_state")
            self._load_limits(arm)
            if self.is_follower:
                if status.get("servo") != 1:
                    raise RuntimeError(f"{cfg.ip} 伺服未使能（servo={status.get('servo')}），驱动不会自动使能，请现场确认后处理")
                self._apply_control_mode(arm)
                q = self._read_joints(arm)
                outside = {name for name, v, (lo, hi) in zip(ARM_JOINTS, q, self._limits) if not lo <= v <= hi}
                with self._lock:
                    self._target = list(q)
                    self._cmd = list(q)
                    self._gripper_target = None
                    self._approaching = False
                    self._synced = False
                    self._got_command = False
                    self._outside = outside
                if outside:
                    detail = "，".join(
                        f"{name}={math.degrees(v):.1f}°（范围 {math.degrees(lo):.1f}~{math.degrees(hi):.1f}°）"
                        for name, v, (lo, hi) in zip(ARM_JOINTS, q, self._limits)
                        if name in outside
                    )
                    logger.warning(
                        "%s 当前姿态超出有效范围：%s。驱动不会主动拉回；这些关节只接受朝范围内的命令。",
                        cfg.ip,
                        detail,
                    )
            elif cfg.control_mode == "teach":
                if status.get("servo") != 1 or self._fsm not in ("POSITION", "CURRENT"):
                    raise RuntimeError(
                        f"{cfg.ip} 主臂 fsm={self._fsm} servo={status.get('servo')}，无法进入拖动模式；"
                        "驱动不会自动使能，请现场确认后处理"
                    )
                self._apply_control_mode(arm)
                logger.info(
                    "%s 主臂处于拖动模式（状态 %s），可以用手拖动；断开时%s",
                    cfg.ip,
                    self._fsm,
                    f"恢复 {FSM_NAMES[self._original_mode]}" if self._mode_touched and self._original_mode is not None else "不改模式",
                )
            self._arm = arm
        except Exception:
            arm.disconnect()
            raise
        if self.is_follower and self._start_worker:
            self._stop.clear()
            self._worker = threading.Thread(target=self._worker_loop, name=f"a3t-stream-{cfg.ip}", daemon=True)
            self._worker.start()
        logger.info("%s 已连接：role=%s fsm=%s gripper_max=%.4f m", cfg.ip, cfg.role, self._fsm, self._gripper_max)

    def _wait_first_state(self, arm: Any) -> None:
        deadline = time.monotonic() + self.config.connect_timeout
        while time.monotonic() < deadline:
            q = arm.get_joint_pos()
            if q and len(q) >= N_ARM:
                return
            time.sleep(0.02)
        raise TimeoutError(f"{self.config.ip} 未收到关节状态")

    def _load_limits(self, arm: Any) -> None:
        params = arm.get_config() or {}
        lower = params.get("limit_lower") or [JOINT_LIMITS[j][0] for j in ARM_JOINTS]
        upper = params.get("limit_upper") or [JOINT_LIMITS[j][1] for j in ARM_JOINTS]
        margin = self.config.limit_margin
        hard = [(float(lo) + margin, float(hi) - margin) for lo, hi in zip(lower[:N_ARM], upper[:N_ARM])]
        safe = self.config.resolved_safe_limits()
        self._limits = []
        for name, (lo, hi) in zip(ARM_JOINTS, hard):
            if safe is not None:
                lo, hi = max(lo, safe[name][0]), min(hi, safe[name][1])
                if lo >= hi:
                    raise ValueError(f"{name} 的安全范围与控制器限位（内缩 {margin} rad 后）没有交集，请检查 safe_limits")
            self._limits.append((lo, hi))
        if self.is_follower:
            logger.info(
                "%s 有效关节范围（deg，safe_limits=%s）：%s",
                self.config.ip,
                self.safe_limits_source,
                "，".join(f"{n} {math.degrees(lo):.1f}~{math.degrees(hi):.1f}" for n, (lo, hi) in zip(ARM_JOINTS, self._limits)),
            )
        if self.config.gripper_max is not None:
            self._gripper_max = float(self.config.gripper_max)
        else:
            eeff = arm.get_eeff_config() or {}
            upper_g = eeff.get("eeff_upper") or [GRIPPER_LIMITS[1]]
            self._gripper_max = float(upper_g[0])
        specs = [
            ActuatorSpec(
                name=name,
                kind="revolute",
                min_position=lo,
                max_position=hi,
                max_velocity=MAX_VELOCITY[i],
                max_effort=RATED_EFFORT[i],
            )
            for i, (name, (lo, hi)) in enumerate(zip(ARM_JOINTS, self._limits))
        ]
        specs.append(ActuatorSpec(name=GRIPPER_JOINT, kind="prismatic", min_position=0.0, max_position=self._gripper_max))
        self._specs = {spec.name: spec for spec in specs}
        self._filter_specs = {
            spec.name: spec if spec.name == GRIPPER_JOINT else dataclasses.replace(spec, min_position=None, max_position=None)
            for spec in specs
        }

    def _apply_control_mode(self, arm: Any) -> None:
        wanted = CONTROL_MODES[self.config.control_mode]
        if wanted is None:
            return
        expect = FSM_NAMES[wanted]
        if self._fsm == expect:
            return
        self._original_mode = next((k for k, v in FSM_NAMES.items() if v == self._fsm), None)
        self._switch_mode(arm, wanted)
        self._mode_touched = True
        self._fsm = expect

    def _switch_mode(self, arm: Any, mode: int, timeout: float = 5.0) -> None:
        expect = FSM_NAMES[mode]
        try:
            arm.task_stop()  # 有活动跟踪任务时切模式会被拒
        except Exception:  # noqa: BLE001
            pass
        time.sleep(0.3)
        deadline = time.monotonic() + timeout
        while True:
            arm.set_control_mode(mode)
            time.sleep(0.2)
            got = (arm.get_status() or {}).get("fsm_state")
            if got == expect:
                return
            if time.monotonic() > deadline:
                raise RuntimeError(f"{self.config.ip} 切换到 {expect} 未确认生效（当前 {got}）")
            time.sleep(0.3)

    def disconnect(self) -> None:
        self._stop.set()
        if self._worker is not None:
            self._worker.join(timeout=2.0)
            self._worker = None
        arm = self._arm
        self._arm = None
        if arm is None:
            return
        try:
            if self._mode_touched and self._original_mode is not None:
                self._switch_mode(arm, self._original_mode)
                logger.info("%s 已恢复控制模式 %s", self.config.ip, FSM_NAMES[self._original_mode])
        except Exception as exc:  # noqa: BLE001
            logger.error("%s 恢复控制模式失败：%s", self.config.ip, exc)
        finally:
            self._mode_touched = False
            arm.disconnect()

    # ------------------------------------------------------------------ 状态
    @staticmethod
    def _read_joints(arm: Any) -> list[float]:
        q = arm.get_joint_pos()
        if not q or len(q) < N_ARM:
            raise RuntimeError("关节状态不可用")
        return [float(v) for v in q[:N_ARM]]

    def get_state(self) -> JointState:
        arm = self._arm
        if arm is None:
            raise RuntimeError("driver 未连接")
        q = self._read_joints(arm)
        dq = [float(v) for v in (arm.get_joint_vel() or [0.0] * N_ARM)[:N_ARM]]
        tau = [float(v) for v in (arm.get_joint_tau() or [0.0] * N_ARM)[:N_ARM]]
        # 主臂夹爪完全闭合时读数约 -0.003；Forge 语义为开口 ≥ 0
        g = max(0.0, float(arm.get_gripper_pos() or 0.0))
        gv = float(arm.get_gripper_vel() or 0.0)
        gt = float(arm.get_gripper_tau() or 0.0)
        return JointState(name=list(ALL_JOINTS), position=q + [g], velocity=dq + [gv], effort=tau + [gt])

    # ------------------------------------------------------------------ 命令
    def set_command(self, command: JointCommand) -> None:
        if not self.is_follower:
            logger.warning("主臂只读，忽略命令")
            return
        if self._arm is None:
            raise RuntimeError("driver 未连接")
        if command.mode != "position":
            logger.warning("只支持 position 命令，忽略 mode=%s", command.mode)
            self.stats["rejected"] += 1
            return
        values = dict(zip(command.name, command.position))
        if not values:
            return
        if any(not math.isfinite(float(v)) for v in values.values()):
            logger.error("命令含 NaN/Inf，整条拒收：%s", values)
            self.stats["rejected"] += 1
            return
        # 过滤未知关节名、裁剪夹爪；关节位置在下面按有效范围裁剪
        filtered = clip_and_validate_position_command(command, self._filter_specs)
        new_values = dict(zip(filtered.name, filtered.position))
        changed = any(abs(new_values[k] - float(values[k])) > 1e-9 for k in new_values)
        recovered: list[str] = []
        with self._lock:
            for index, name in enumerate(ARM_JOINTS):
                if name not in new_values:
                    continue
                value = self._clip_joint(index, float(new_values[name]))
                changed = changed or abs(value - float(new_values[name])) > 1e-9
                self._target[index] = value
                lo, hi = self._limits[index]
                if name in self._outside and lo <= value <= hi:
                    self._outside.discard(name)
                    recovered.append(name)
            if GRIPPER_JOINT in new_values:
                self._gripper_target = float(new_values[GRIPPER_JOINT])
            self._got_command = True
        if changed:
            self.stats["clipped"] += 1
        if recovered:
            logger.info("%s %s 的目标已回到有效范围，恢复正常裁剪", self.config.ip, "、".join(recovered))
        self.stats["commands"] += 1

    def _clip_joint(self, index: int, value: float) -> float:
        """按有效范围裁剪一个关节目标（调用方持有 _lock）。

        当前目标在范围外时，允许的区间扩展到当前目标为止：目标可以保持或朝范围内移动，
        不能继续往外，也不会被一下拉到边界。
        """
        lo, hi = self._limits[index]
        current = self._target[index]
        return min(max(value, min(lo, current)), max(hi, current))

    # ------------------------------------------------------------------ 跟踪流
    def step(self, dt: float) -> list[float]:
        """计算并下发一个周期的目标；返回本周期下发的关节值。后台线程每周期调用一次。"""
        arm = self._arm
        if arm is None:
            raise RuntimeError("driver 未连接")
        cfg = self.config
        with self._lock:
            target = list(self._target)
            gripper = self._gripper_target
            cmd = list(self._cmd)
            got_command = self._got_command
        gap = max(abs(t - c) for t, c in zip(target, cmd))
        may_approach = not cfg.approach_once or not self._synced
        if gap > cfg.approach_trigger and not self._approaching and may_approach:
            self._approaching = True
            logger.info("%s 目标与当前下发值相差 %.3f rad，按 %.2f rad/s 逼近", cfg.ip, gap, cfg.approach_speed)
        elif got_command and not self._approaching and not self._synced and gap <= cfg.approach_trigger:
            self._synced = True  # 第一条命令就在附近，不需要逼近
        speed = cfg.approach_speed if self._approaching else cfg.max_joint_speed
        limit = speed * dt
        new = [c + max(-limit, min(limit, t - c)) for c, t in zip(cmd, target)]
        if self._approaching and max(abs(t - n) for t, n in zip(target, new)) <= cfg.approach_tolerance:
            self._approaching = False
            self._synced = True
            logger.info("%s 逼近完成，转入正常跟随", cfg.ip)
        with self._lock:
            self._cmd = new
        use_eeff = self._fsm == "MIT"
        arm.track_joint(new, -1.0 if (gripper is None or use_eeff) else gripper)
        if gripper is not None and use_eeff:
            self._send_gripper_eeff(arm, gripper)
        self.stats["cycles"] += 1
        return new

    def _send_gripper_eeff(self, arm: Any, value: float) -> None:
        last, last_t = self._gripper_sent
        now = time.monotonic()
        if last is not None and abs(value - last) < self.config.gripper_deadband:
            return
        if now - last_t < 1.0 / self.config.gripper_send_hz:
            return
        arm.set_eeff([value], [0.0], [self.config.gripper_tau])
        self._gripper_sent = (value, now)

    def _worker_loop(self) -> None:
        period = 1.0 / self.config.rate_hz
        next_t = time.monotonic()
        while not self._stop.is_set():
            try:
                self.step(period)
            except Exception as exc:  # noqa: BLE001
                self.stats["errors"] += 1
                if self.stats["errors"] <= 5 or self.stats["errors"] % 100 == 0:
                    logger.error("%s 跟踪流异常（第 %d 次）：%s", self.config.ip, self.stats["errors"], exc)
            next_t += period
            delay = next_t - time.monotonic()
            if delay > 0:
                self._stop.wait(delay)
            else:
                next_t = time.monotonic()

    @property
    def current_target(self) -> list[float]:
        with self._lock:
            return list(self._target)

    @property
    def last_command(self) -> list[float]:
        with self._lock:
            return list(self._cmd)
