#!/usr/bin/env python3
"""按现场布局生成双臂仿真场景 assets/mjcf/scene_dual.xml。

内容：
- 由单臂模型 cvte_a3t.xml 复制出左右两台从臂：
  - 左臂对应 103，名字前缀 left/；
  - 右臂对应 104，名字前缀 right/；
- 一张台面；
- 一台与真机顶部相机同位置、同视场角的虚拟相机 top。

世界坐标系：
- 原点：顶部相机在台面上的投影点；
- +x：指向右臂（104）；
- +y：顶部相机画面的"上方"；
- +z：竖直向上；台面 z = 0（底座安装在台面上）。

现场实测（2026-11-26，卷尺）：
- 左右从臂 J1 中心距顶部相机均为 0.22 m（两台底座相距 0.44 m，相机在两者正中）；
- 顶部相机离台面 0.85 m，竖直朝下；
- 顶部相机内参由相机读取：640x480，fy=460.44 -> fovy 55.06°。

两台底座的朝向（--yaw-left / --yaw-right）由仿真顶视画面与真机顶部相机画面比对确定，
结果见 docs/validation.md。

用法（仓库根目录）：
    python scripts/build_dual_scene.py
    python scripts/build_dual_scene.py --yaw-left 90 --yaw-right 90
"""

from __future__ import annotations

import argparse
import copy
import math
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from robots_cvte_a3t.constants import HOME  # noqa: E402

MJCF_DIR = ROOT / "assets" / "mjcf"
ROBOT_XML = MJCF_DIR / "cvte_a3t.xml"
OUTPUT = MJCF_DIR / "scene_dual.xml"

HALF_SPACING = 0.22  # m，J1 中心到相机投影点
CAMERA_HEIGHT = 0.85  # m
CAMERA_FOVY = 55.06  # deg，由 fy=460.44、高 480 px 计算
DEFAULT_YAW_LEFT = 90.0  # deg，待画面比对确定
DEFAULT_YAW_RIGHT = 90.0

NAMED_TAGS = {"body", "joint", "site", "geom", "camera", "light"}


def _fmt(values) -> str:
    return " ".join(f"{float(v):.6g}" for v in values)


def _yaw_quat(deg: float) -> str:
    half = math.radians(deg) / 2
    return _fmt((math.cos(half), 0.0, 0.0, math.sin(half)))


def _prefixed(element: ET.Element, prefix: str, ref_keys: tuple[str, ...]) -> ET.Element:
    out = copy.deepcopy(element)
    for node in out.iter():
        if node.tag in NAMED_TAGS | {"position", "fixed", "joint"} and "name" in node.attrib:
            node.set("name", prefix + node.get("name"))
        for key in ref_keys:
            if key in node.attrib:
                node.set(key, prefix + node.get(key))
    return out


def build(
    yaw_left: float,
    yaw_right: float,
    output: Path,
    half_spacing: float = HALF_SPACING,
    base_y: float = 0.0,
) -> ET.ElementTree:
    robot = ET.parse(ROBOT_XML).getroot()
    scene = ET.Element("mujoco", model="cvte_a3t_dual_scene")
    scene.append(ET.Comment(" 由 scripts/build_dual_scene.py 生成，勿手改 "))
    for tag in ("compiler", "option", "default"):
        element = robot.find(tag)
        if element is not None:
            scene.append(copy.deepcopy(element))
    # 网格目录按输出文件位置取相对路径，场景文件放在别处也能加载
    scene.find("compiler").set("meshdir", os.path.relpath(ROOT / "assets" / "meshes", output.resolve().parent))
    ET.SubElement(scene, "statistic", center="0 0.15 0.3", extent="1.0")
    visual = ET.SubElement(scene, "visual")
    ET.SubElement(visual, "headlight", diffuse="0.6 0.6 0.6", ambient="0.35 0.35 0.35", specular="0 0 0")
    ET.SubElement(visual, "global", azimuth="90", elevation="-35", offwidth="1280", offheight="720")

    asset = copy.deepcopy(robot.find("asset"))
    ET.SubElement(asset, "texture", type="skybox", builtin="gradient", rgb1="0.35 0.45 0.6", rgb2="0 0 0", width="512", height="3072")
    ET.SubElement(asset, "material", name="table", rgba="0.92 0.92 0.92 1", reflectance="0.05")
    ET.SubElement(asset, "material", name="floor", rgba="0.25 0.3 0.35 1")
    scene.append(asset)

    world = ET.SubElement(scene, "worldbody")
    ET.SubElement(world, "light", pos="0 0 2.5", dir="0 0 -1", directional="true")
    ET.SubElement(world, "geom", name="floor", type="plane", size="3 3 0.05", pos="0 0 -0.75", material="floor")
    ET.SubElement(world, "geom", name="table", type="box", size="0.6 0.45 0.01", pos="0 0.1 -0.01", material="table")
    ET.SubElement(
        world, "camera", name="top", pos=_fmt((0, 0, CAMERA_HEIGHT)), quat="1 0 0 0", fovy=f"{CAMERA_FOVY}"
    )
    ET.SubElement(world, "camera", name="overview", pos="0 -1.2 0.9", xyaxes="1 0 0 0 0.6 0.8")

    base = robot.find("worldbody/body")
    equality = ET.Element("equality")
    tendon = ET.Element("tendon")
    contact = ET.Element("contact")  # 单臂模型里排除的接触对，按前缀复制给每台臂
    actuator = ET.Element("actuator")

    def children(tag: str) -> list[ET.Element]:
        element = robot.find(tag)
        return list(element) if element is not None else []

    for prefix, x, yaw in (("left/", -half_spacing, yaw_left), ("right/", half_spacing, yaw_right)):
        body = _prefixed(base, prefix, ())
        body.set("pos", _fmt((x, base_y, 0.0)))
        body.set("quat", _yaw_quat(yaw))
        world.append(body)
        for element in children("equality"):
            equality.append(_prefixed(element, prefix, ("joint1", "joint2")))
        for element in children("tendon"):
            tendon.append(_prefixed(element, prefix, ("joint",)))
        for element in children("contact"):
            contact.append(_prefixed(element, prefix, ("body1", "body2")))
        for element in children("actuator"):
            actuator.append(_prefixed(element, prefix, ("joint", "tendon")))
    scene.extend([equality, tendon, contact, actuator])

    keyframe = ET.SubElement(scene, "keyframe")
    qpos = (list(HOME) + [0.0, 0.0]) * 2
    ctrl = (list(HOME) + [0.0]) * 2
    ET.SubElement(keyframe, "key", name="home", qpos=_fmt(qpos), ctrl=_fmt(ctrl))
    ET.indent(scene, space="  ")
    return ET.ElementTree(scene)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--yaw-left", type=float, default=DEFAULT_YAW_LEFT, help="左臂底座朝向 deg（绕 z）")
    parser.add_argument("--yaw-right", type=float, default=DEFAULT_YAW_RIGHT, help="右臂底座朝向 deg（绕 z）")
    parser.add_argument("--half-spacing", type=float, default=HALF_SPACING, help="J1 中心到中线的距离 m")
    parser.add_argument("--base-y", type=float, default=0.0, help="底座相对相机投影点的前后偏移 m（负值在相机后方）")
    parser.add_argument("--output", type=Path, default=OUTPUT)
    args = parser.parse_args(argv)
    tree = build(args.yaw_left, args.yaw_right, args.output, args.half_spacing, args.base_y)
    tree.write(args.output, encoding="utf-8", xml_declaration=False)

    import mujoco

    model = mujoco.MjModel.from_xml_path(str(args.output))
    print(
        f"已生成 {args.output.relative_to(ROOT) if args.output.is_relative_to(ROOT) else args.output}："
        f"nq={model.nq} nu={model.nu} ncam={model.ncam}，yaw 左 {args.yaw_left}° / 右 {args.yaw_right}°"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
