"""不接硬件的 pycarm 替身（只实现本驱动用到的 CArmSingleCol 接口），用于单元测试和 --fake 运行。

行为：
- 每次 track_joint 让关节向目标走一半（一阶滞后），夹爪同理；
- 记录所有调用，便于测试断言；
- 状态字段与真机一致：fsm_state、servo、state、arm_name。
"""

from __future__ import annotations

import threading
from typing import Any

from .constants import ARM_JOINTS, HOME, JOINT_LIMITS


class FakeCArm:
    def __init__(self, server_ip: str = "fake", role: str = "follower", joints: list[float] | None = None) -> None:
        self.server_ip = server_ip
        self._lock = threading.Lock()
        self._connected = False
        self.q = list(joints or HOME)
        self.dq = [0.0] * len(ARM_JOINTS)
        self.gripper = -0.003 if role == "master" else 0.0
        self.fsm = "CURRENT" if role == "master" else "POSITION"
        self.servo = 1
        self.state = 0
        self.calls: list[tuple[str, tuple]] = []

    def _log(self, name: str, *args: Any) -> None:
        with self._lock:
            self.calls.append((name, args))

    def called(self, name: str) -> list[tuple]:
        with self._lock:
            return [args for n, args in self.calls if n == name]

    # 连接
    def connect(self, server_ip: str = "fake", port: int = 8090, timeout: float = 1.0) -> int:
        self._log("connect", server_ip, port)
        self._connected = True
        return 1

    def disconnect(self) -> int:
        self._log("disconnect")
        self._connected = False
        return 1

    def is_connected(self) -> bool:
        return self._connected

    # 状态
    def get_status(self) -> dict:
        return {"arm_name": "A3_DM86_T", "fsm_state": self.fsm, "servo": self.servo, "state": self.state, "tool": 1}

    def get_config(self) -> dict:
        return {
            "limit_lower": [JOINT_LIMITS[j][0] for j in ARM_JOINTS],
            "limit_upper": [JOINT_LIMITS[j][1] for j in ARM_JOINTS],
        }

    def get_eeff_config(self) -> dict:
        return {"eeff_type": "gripper", "eeff_lower": [0.0], "eeff_upper": [0.077]}

    def get_joint_pos(self) -> list[float]:
        return list(self.q) if self._connected else []

    def get_joint_vel(self) -> list[float]:
        return list(self.dq)

    def get_joint_tau(self) -> list[float]:
        return [0.0] * len(ARM_JOINTS)

    def get_gripper_pos(self) -> float:
        return self.gripper

    def get_gripper_vel(self) -> float:
        return 0.0

    def get_gripper_tau(self) -> float:
        return 0.0

    # 命令
    def track_joint(self, targets: list[float], eeff_pos: float = -1) -> int:
        self._log("track_joint", list(targets), eeff_pos)
        self.dq = [(t - q) * 0.5 for t, q in zip(targets, self.q)]
        self.q = [q + 0.5 * (t - q) for q, t in zip(self.q, targets)]
        if eeff_pos >= 0 and self.fsm != "MIT":
            self.gripper += 0.5 * (eeff_pos - self.gripper)
        return 1

    def set_eeff(self, pos: list[float], vel: list[float], tau: list[float]) -> int:
        self._log("set_eeff", list(pos), list(tau))
        self.gripper = pos[0]
        return 1

    def set_control_mode(self, mode: int) -> int:
        self._log("set_control_mode", mode)
        self.fsm = {0: "IDLE", 1: "POSITION", 2: "MIT", 3: "CURRENT", 4: "PF"}[mode]
        return 1

    def task_stop(self) -> int:
        self._log("task_stop")
        return 1
