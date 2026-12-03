"""由 URDF 推导 Modified DH（Craig）参数，支持相邻关节轴平行或相交。

约定：^{i-1}T_i = Rx(alpha_{i-1}) · Tx(a_{i-1}) · Rz(theta0_i + q_i) · Tz(d_i)

做法：
1. 在 q=0 时，按 URDF 求每个关节轴在底座系中的方向 z_i 和轴上一点；
2. 相邻轴的处理：
   - 异面：x_i 取公垂线；
   - 相交：x_i = z_i × z_{i+1}；
   - 平行：公垂线不唯一，取过上一条公垂线落点的那一条，使 d_i = 0；
3. frame 0 取底座原点（在 J1 轴上），x_0 = x_1；最后一个 frame 的 x 取法兰 x 在垂直于 z_n 平面上的投影；
4. 由相邻 frame 的相对变换分解出 alpha、a、theta0、d，并给出 frame n 到法兰的固定变换。
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .constants import ARM_JOINTS
from .urdf_fk import UrdfModel, homogeneous

EPS = 1e-9
FLANGE_LINK = "gripper_base"


@dataclass(frozen=True)
class MdhRow:
    alpha: float  # alpha_{i-1}，rad
    a: float  # a_{i-1}，m
    theta0: float  # 零位偏置，rad
    d: float  # d_i，m


def _rx(angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _rz(angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def mdh_link(row: MdhRow, q: float) -> np.ndarray:
    first = homogeneous(_rx(row.alpha), np.array([row.a, 0.0, 0.0]))
    second = homogeneous(_rz(row.theta0 + q), np.array([0.0, 0.0, row.d]))
    return first @ second


def _common_normal(p1, d1, p2, d2, anchor, reference):
    """返回 (x 方向, 轴1上的落点, 轴2上的落点)。

    相交时 x 的正负可任选，取与 reference（上一坐标系的 x）同向的一侧。
    """
    cross = np.cross(d1, d2)
    if np.linalg.norm(cross) < EPS:  # 平行：取过 anchor 的公垂线
        v = (p2 - anchor) - np.dot(p2 - anchor, d1) * d1
        if np.linalg.norm(v) < EPS:
            raise ValueError("相邻关节轴重合，无法确定公垂线")
        return v / np.linalg.norm(v), anchor, anchor + v
    w = p1 - p2
    b, dd, e = np.dot(d1, d2), np.dot(d1, w), np.dot(d2, w)
    den = 1.0 - b * b
    s, t = (b * e - dd) / den, (e - b * dd) / den
    q1, q2 = p1 + s * d1, p2 + t * d2
    v = q2 - q1
    if np.linalg.norm(v) < EPS:  # 相交
        x = cross / np.linalg.norm(cross)
        return (-x if np.dot(x, reference) < 0 else x), q1, q1
    return v / np.linalg.norm(v), q1, q2


def _frame(x: np.ndarray, z: np.ndarray, origin: np.ndarray) -> np.ndarray:
    return homogeneous(np.column_stack([x, np.cross(z, x), z]), origin)


@dataclass
class MdhModel:
    rows: list[MdhRow]
    base: np.ndarray  # 底座系 -> frame 0
    tool: np.ndarray  # frame n -> 法兰（gripper_base）

    def fk(self, q: list[float] | np.ndarray) -> np.ndarray:
        pose = self.base.copy()
        for row, qi in zip(self.rows, q):
            pose = pose @ mdh_link(row, float(qi))
        return pose @ self.tool


def from_urdf(path: str | Path, joints: tuple[str, ...] = ARM_JOINTS) -> MdhModel:
    urdf = UrdfModel(path)
    zero = urdf.link_poses({})
    points, dirs = [], []
    for name in joints:
        joint = urdf.joints[name]
        frame = zero[joint.parent] @ joint.origin  # 关节坐标系（q=0）
        axis = frame[:3, :3] @ (joint.axis / np.linalg.norm(joint.axis))
        points.append(frame[:3, 3])
        dirs.append(axis)
    flange = zero[FLANGE_LINK]
    n = len(joints)

    x_axes: list[np.ndarray] = [np.zeros(3)] * (n + 1)
    origins: list[np.ndarray] = [np.zeros(3)] * (n + 1)
    foot_next: np.ndarray | None = None
    reference = np.array([1.0, 0.0, 0.0])  # 底座 x
    for i in range(n - 1):
        anchor = foot_next if foot_next is not None else points[i]
        x, foot_i, foot_next = _common_normal(points[i], dirs[i], points[i + 1], dirs[i + 1], anchor, reference)
        x_axes[i + 1] = x
        reference = x
        origins[i + 1] = foot_i
    origins[n] = foot_next
    proj = flange[:3, 0] - np.dot(flange[:3, 0], dirs[-1]) * dirs[-1]
    x_axes[n] = proj / np.linalg.norm(proj)
    x_axes[0] = x_axes[1]
    origins[0] = np.zeros(3)
    if np.linalg.norm(np.cross(points[0] - origins[0], dirs[0])) > 1e-6:
        raise ValueError("底座原点不在 J1 轴上，需要另设 frame 0")

    frames = [_frame(x_axes[0], dirs[0], origins[0])] + [_frame(x_axes[i], dirs[i - 1], origins[i]) for i in range(1, n + 1)]
    rows = []
    for i in range(1, n + 1):
        rel = np.linalg.inv(frames[i - 1]) @ frames[i]
        r, p = rel[:3, :3], rel[:3, 3]
        alpha = float(np.arctan2(-r[1, 2], r[2, 2]))
        rz = _rx(alpha).T @ r
        theta0 = float(np.arctan2(rz[1, 0], rz[0, 0]))
        a = float(p[0])
        d = float(p[2] / np.cos(alpha)) if abs(np.cos(alpha)) > 1e-6 else float(-p[1] / np.sin(alpha))
        predicted = np.array([a, -d * np.sin(alpha), d * np.cos(alpha)])
        if np.linalg.norm(p - predicted) > 1e-6:
            raise ValueError(f"第 {i} 个变换不符合 MDH 形式（残差 {np.linalg.norm(p - predicted):.2e}）")
        rows.append(MdhRow(alpha=alpha, a=a, theta0=theta0, d=d))
    return MdhModel(rows=rows, base=frames[0], tool=np.linalg.inv(frames[n]) @ flange)
