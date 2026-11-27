"""只依赖 numpy 的 URDF 正运动学，用于资产自检、MDH 推导和测试。

不处理 floating/planar 关节；支持 revolute、continuous、prismatic、fixed 和 mimic。
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np


def _floats(text: str | None, default: tuple[float, ...]) -> np.ndarray:
    if not text:
        return np.array(default, dtype=float)
    return np.array([float(v) for v in text.split()], dtype=float)


def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF 约定：R = Rz(yaw) @ Ry(pitch) @ Rx(roll)。"""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def axis_angle_matrix(axis: np.ndarray, angle: float) -> np.ndarray:
    x, y, z = np.asarray(axis, dtype=float) / np.linalg.norm(axis)
    c, s, t = np.cos(angle), np.sin(angle), 1.0 - np.cos(angle)
    return np.array(
        [
            [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
        ]
    )


def homogeneous(rotation: np.ndarray, translation: np.ndarray) -> np.ndarray:
    out = np.eye(4)
    out[:3, :3] = rotation
    out[:3, 3] = translation
    return out


@dataclass(frozen=True)
class UrdfJoint:
    name: str
    type: str
    parent: str
    child: str
    xyz: np.ndarray
    rpy: np.ndarray
    axis: np.ndarray
    lower: float | None
    upper: float | None
    mimic: tuple[str, float, float] | None  # (joint, multiplier, offset)

    @property
    def origin(self) -> np.ndarray:
        return homogeneous(rpy_matrix(*self.rpy), self.xyz)


class UrdfModel:
    """解析 URDF 的关节树，按关节角计算每个 link 的世界位姿。"""

    def __init__(self, path: str | Path) -> None:
        root = ET.parse(path).getroot()
        self.name = root.get("name", "")
        self.links = [link.get("name") for link in root.findall("link")]
        self.joints: dict[str, UrdfJoint] = {}
        for element in root.findall("joint"):
            origin = element.find("origin")
            axis = element.find("axis")
            limit = element.find("limit")
            mimic = element.find("mimic")
            joint = UrdfJoint(
                name=element.get("name"),
                type=element.get("type"),
                parent=element.find("parent").get("link"),
                child=element.find("child").get("link"),
                xyz=_floats(origin.get("xyz") if origin is not None else None, (0, 0, 0)),
                rpy=_floats(origin.get("rpy") if origin is not None else None, (0, 0, 0)),
                axis=_floats(axis.get("xyz") if axis is not None else None, (1, 0, 0)),
                lower=float(limit.get("lower")) if limit is not None and limit.get("lower") else None,
                upper=float(limit.get("upper")) if limit is not None and limit.get("upper") else None,
                mimic=(
                    (
                        mimic.get("joint"),
                        float(mimic.get("multiplier", 1.0)),
                        float(mimic.get("offset", 0.0)),
                    )
                    if mimic is not None
                    else None
                ),
            )
            self.joints[joint.name] = joint
        self._by_child = {joint.child: joint for joint in self.joints.values()}
        children = {joint.child for joint in self.joints.values()}
        roots = [link for link in self.links if link not in children]
        if len(roots) != 1:
            raise ValueError(f"URDF 应只有一个根 link，实际 {roots}")
        self.root_link = roots[0]

    def joint_value(self, name: str, q: dict[str, float]) -> float:
        joint = self.joints[name]
        if joint.mimic is not None:
            ref, multiplier, offset = joint.mimic
            return multiplier * q.get(ref, 0.0) + offset
        return q.get(name, 0.0)

    def link_poses(self, q: dict[str, float]) -> dict[str, np.ndarray]:
        """返回 {link: 4x4 世界位姿}；q 中缺省的关节按 0 处理。"""
        poses: dict[str, np.ndarray] = {self.root_link: np.eye(4)}

        def pose(link: str) -> np.ndarray:
            if link in poses:
                return poses[link]
            joint = self._by_child[link]
            transform = pose(joint.parent) @ joint.origin
            value = self.joint_value(joint.name, q)
            if joint.type in ("revolute", "continuous"):
                transform = transform @ homogeneous(axis_angle_matrix(joint.axis, value), np.zeros(3))
            elif joint.type == "prismatic":
                transform = transform @ homogeneous(np.eye(3), joint.axis / np.linalg.norm(joint.axis) * value)
            elif joint.type != "fixed":
                raise ValueError(f"不支持的关节类型 {joint.type}（{joint.name}）")
            poses[link] = transform
            return transform

        for link in self.links:
            pose(link)
        return poses
