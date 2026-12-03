#!/usr/bin/env python3
"""由厂商 URDF 生成 MuJoCo 模型 assets/mjcf/cvte_a3t.xml 与 assets/mjcf/scene.xml。

生成步骤：
1. 读取 assets/urdf/carm_a3t.urdf（厂商原件副本，不修改）。在临时副本里加入
   <mujoco><compiler .../></mujoco>，用 MuJoCo 自带的 URDF 解析器编译，再用
   mj_saveLastXML 导出原始 MJCF。
2. 后处理：
   - 把底座几何体包进 base_link body；
   - 各 body 打开 gravcomp（对应控制器的重力补偿）；
   - 臂体参与碰撞：对地面（= 底座安装面）和不相邻连杆之间都会产生接触。只排除两类正常接触：
     base_link 与 link1（底座固定在世界上，MuJoCo 不自动过滤；两者网格凸包在安装面处重叠），
     以及两个手指之间（夹爪闭合时本来就会接触）；
   - 两指加等量约束，并加 gripper_opening tendon（两指位移之和 = 总开口）；
   - 加 position 执行器：6 个关节 + 夹爪；
   - 加 flange / gripper_center site 和 home keyframe。
3. 写 scene.xml：地面、灯光、观察相机。
4. 结构自检：
   - 关节名、顺序、轴、限位与 URDF 一致；
   - 随机位形下，MJCF 各 body 位姿与 URDF 正运动学一致：位置误差 < 1e-6 m，姿态误差 < 1e-5 rad；
   - 碰撞已启用；HOME、现场安全范围 sweep 和仿真 sweep（SIM_SWEEP_LIMITS_DEG）的每个航点都没有接触。

用法（仓库根目录）：
    python scripts/urdf_to_mjcf.py            # 生成并自检
    python scripts/urdf_to_mjcf.py --check    # 只自检已有文件
"""

from __future__ import annotations

import argparse
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from robots_cvte_a3t.constants import (  # noqa: E402
    ARM_JOINTS,
    FINGER_JOINTS,
    GRIPPER_LIMITS,
    HOME,
    JOINT_LIMITS,
    SIM_SWEEP_LIMITS,
)
from robots_cvte_a3t.sim_check import pose_contacts, summarize  # noqa: E402
from robots_cvte_a3t.sweep import range_sweep_plan  # noqa: E402
from robots_cvte_a3t.urdf_fk import UrdfModel  # noqa: E402

URDF = ROOT / "assets" / "urdf" / "carm_a3t.urdf"
MESH_DIR = ROOT / "assets" / "meshes"
MJCF_DIR = ROOT / "assets" / "mjcf"
ROBOT_XML = MJCF_DIR / "cvte_a3t.xml"
SCENE_XML = MJCF_DIR / "scene.xml"

# position 执行器参数：(kp, kv, 力限 N·m)。
# 力限约为额定力矩的 2 倍（技术规格 1.2：30/30/9/9/9/3 N·m）。
# URDF 的 effort=100 是导出工具的占位值，不采用。
ARM_GAINS: dict[str, tuple[float, float, float]] = {
    "joint1": (300.0, 20.0, 60.0),
    "joint2": (300.0, 20.0, 60.0),
    "joint3": (150.0, 10.0, 18.0),
    "joint4": (150.0, 10.0, 18.0),
    "joint5": (150.0, 10.0, 18.0),
    "joint6": (50.0, 3.0, 6.0),
}
ARMATURE: dict[str, float] = {
    "joint1": 0.05,
    "joint2": 0.05,
    "joint3": 0.03,
    "joint4": 0.02,
    "joint5": 0.02,
    "joint6": 0.01,
}
GRIPPER_GAIN = (300.0, 10.0, 27.0)  # 力限取 URDF effort=27 N
ARM_RGBA = "0.85 0.85 0.86 1"
DARK_RGBA = "0.15 0.15 0.16 1"
DARK_BODIES = {"base_link", "gripper_base", "gripper_right", "gripper_left"}
# 排除的接触对（理由见文件头说明）。其余 body 对之间、以及臂与地面之间都检测碰撞。
CONTACT_EXCLUDES: tuple[tuple[str, str], ...] = (("base_link", "link1"), ("gripper_right", "gripper_left"))


def compile_urdf(urdf: Path, mesh_dir: Path) -> str:
    """用 MuJoCo 的 URDF 解析器编译，返回导出的原始 MJCF 文本。"""
    text = urdf.read_text(encoding="utf-8")
    extension = (
        f'<mujoco><compiler meshdir="{mesh_dir}" balanceinertia="true" '
        'discardvisual="true" fusestatic="false" strippath="true"/></mujoco>'
    )
    start = text.index("<robot")
    end = text.index(">", start) + 1
    patched = text[:end] + "\n  " + extension + text[end:]
    with tempfile.TemporaryDirectory() as tmp:
        source = Path(tmp) / urdf.name
        source.write_text(patched, encoding="utf-8")
        model = mujoco.MjModel.from_xml_path(str(source))
        raw = Path(tmp) / "raw.xml"
        mujoco.mj_saveLastXML(str(raw), model)
        return raw.read_text(encoding="utf-8")


def _fmt(values) -> str:
    return " ".join(f"{float(v):.6g}" for v in values)


def build_robot(raw: str) -> ET.ElementTree:
    root = ET.fromstring(raw)
    root.set("model", "cvte_a3t")
    for tag in ("compiler", "option", "size", "default", "statistic"):
        for element in root.findall(tag):
            root.remove(element)
    root.insert(0, ET.Element("compiler", angle="radian", meshdir="../meshes", autolimits="true"))
    root.insert(1, ET.Element("option", timestep="0.002", integrator="implicitfast"))
    default = ET.Element("default")
    ET.SubElement(default, "joint", damping="0.5")
    ET.SubElement(default, "geom", contype="1", conaffinity="1", group="2")
    ET.SubElement(default, "position", ctrllimited="true", forcelimited="true")
    root.insert(2, default)

    # MuJoCo 4 的 URDF 解析器在 fusestatic=false 时已把根 link 生成为 base_link body；
    # 旧版本会把根几何体直接挂在 worldbody 下，这时再包一层。
    worldbody = root.find("worldbody")
    children = list(worldbody)
    already_wrapped = len(children) == 1 and children[0].tag == "body" and children[0].get("name") == "base_link"
    if not already_wrapped:
        base = ET.Element("body", name="base_link", pos="0 0 0")
        for child in children:
            worldbody.remove(child)
            base.append(child)
        worldbody.append(base)

    for body in root.iter("body"):
        body.set("gravcomp", "1")
        rgba = DARK_RGBA if body.get("name") in DARK_BODIES else ARM_RGBA
        for geom in body.findall("geom"):
            geom.set("rgba", rgba)
            for key in ("contype", "conaffinity", "group", "class", "density"):
                geom.attrib.pop(key, None)
        for joint in body.findall("joint"):
            joint.attrib.pop("actuatorfrcrange", None)
            name = joint.get("name")
            if name in ARMATURE:
                joint.set("armature", str(ARMATURE[name]))
            elif name in FINGER_JOINTS:
                joint.set("damping", "2")
                joint.set("armature", "0.001")

    gripper_base = next(b for b in root.iter("body") if b.get("name") == "gripper_base")
    ET.SubElement(gripper_base, "site", name="flange", pos="0 0 0", size="0.006", rgba="1 0 0 0.6", group="4")
    ET.SubElement(
        gripper_base, "site", name="gripper_center", pos="0.0012 0 0.081", size="0.006", rgba="0 0.6 1 0.6", group="4"
    )

    # 两指等量约束：URDF mimic（multiplier=1, offset=0）。解析器若已生成则不重复添加。
    equality = root.find("equality")
    if equality is None:
        equality = ET.SubElement(root, "equality")
    coupled = any(
        {e.get("joint1"), e.get("joint2")} == set(FINGER_JOINTS) for e in equality.findall("joint")
    )
    if not coupled:
        ET.SubElement(
            equality,
            "joint",
            name="gripper_mimic",
            joint1=FINGER_JOINTS[1],
            joint2=FINGER_JOINTS[0],
            polycoef="0 1 0 0 0",
        )

    tendon = ET.SubElement(root, "tendon")
    fixed = ET.SubElement(tendon, "fixed", name="gripper_opening")
    for finger in FINGER_JOINTS:
        ET.SubElement(fixed, "joint", joint=finger, coef="1")

    contact = ET.SubElement(root, "contact")
    for body1, body2 in CONTACT_EXCLUDES:
        ET.SubElement(contact, "exclude", body1=body1, body2=body2)

    actuator = ET.SubElement(root, "actuator")
    for name in ARM_JOINTS:
        kp, kv, force = ARM_GAINS[name]
        low, high = JOINT_LIMITS[name]
        ET.SubElement(
            actuator,
            "position",
            name=name,
            joint=name,
            kp=str(kp),
            kv=str(kv),
            ctrlrange=_fmt((low, high)),
            forcerange=_fmt((-force, force)),
        )
    kp, kv, force = GRIPPER_GAIN
    ET.SubElement(
        actuator,
        "position",
        name="gripper",
        tendon="gripper_opening",
        kp=str(kp),
        kv=str(kv),
        ctrlrange=_fmt(GRIPPER_LIMITS),
        forcerange=_fmt((-force, force)),
    )

    keyframe = ET.SubElement(root, "keyframe")
    ET.SubElement(keyframe, "key", name="home", qpos=_fmt(list(HOME) + [0.0, 0.0]), ctrl=_fmt(list(HOME) + [0.0]))
    ET.indent(root, space="  ")
    return ET.ElementTree(root)


SCENE_TEMPLATE = """<mujoco model="cvte_a3t_scene">
  <!-- 由 scripts/urdf_to_mjcf.py 生成，勿手改 -->
  <include file="cvte_a3t.xml"/>
  <statistic center="0.25 0 0.3" extent="0.9"/>
  <visual>
    <headlight diffuse="0.6 0.6 0.6" ambient="0.3 0.3 0.3" specular="0 0 0"/>
    <global azimuth="140" elevation="-25" offwidth="1280" offheight="720"/>
  </visual>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.35 0.45 0.6" rgb2="0 0 0" width="512" height="3072"/>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.2 0.3 0.4" rgb2="0.1 0.2 0.3" width="512" height="512" mark="edge" markrgb="0.8 0.8 0.8"/>
    <material name="grid" texture="grid" texrepeat="6 6" reflectance="0.15"/>
  </asset>
  <worldbody>
    <light pos="0 0 2.5" dir="0 0 -1" directional="true"/>
    <geom name="floor" type="plane" size="2 2 0.05" material="grid" contype="1" conaffinity="1"/>
    <!-- 观察相机：对准底座上方 0.4 m 的空 body，整条臂入镜（录仿真视频用） -->
    <body name="camera_target" pos="0.1 0 0.4"/>
    <camera name="overview" mode="targetbody" target="camera_target" pos="1.15 -0.95 0.85"/>
  </worldbody>
</mujoco>
"""


def check(scene: Path, samples: int = 300) -> list[str]:
    """结构自检，返回错误列表。"""
    errors: list[str] = []
    model = mujoco.MjModel.from_xml_path(str(scene))
    data = mujoco.MjData(model)
    expected_joints = list(ARM_JOINTS) + list(FINGER_JOINTS)
    names = [model.joint(i).name for i in range(model.njnt)]
    if names != expected_joints:
        errors.append(f"joint 顺序 {names}，期望 {expected_joints}")
    actuators = [model.actuator(i).name for i in range(model.nu)]
    if actuators != list(ARM_JOINTS) + ["gripper"]:
        errors.append(f"actuator 顺序 {actuators}")
    urdf = UrdfModel(URDF)
    for name in ARM_JOINTS:
        jid = model.joint(name).id
        if not np.allclose(model.jnt_range[jid], JOINT_LIMITS[name], atol=1e-6):
            errors.append(f"{name} range {model.jnt_range[jid]} != {JOINT_LIMITS[name]}")
        urdf_joint = urdf.joints[name]
        if (urdf_joint.lower, urdf_joint.upper) != JOINT_LIMITS[name]:
            errors.append(f"{name} constants 与 URDF 限位不一致")
    rng = np.random.default_rng(0)
    worst_pos, worst_rot = 0.0, 0.0
    bodies = ["link1", "link2", "link3", "link4", "link5", "link6", "gripper_base", "gripper_right", "gripper_left"]
    for _ in range(samples):
        q = {name: rng.uniform(*JOINT_LIMITS[name]) for name in ARM_JOINTS}
        q[FINGER_JOINTS[0]] = rng.uniform(0.0, GRIPPER_LIMITS[1] / 2)
        data.qpos[:] = [q[n] for n in ARM_JOINTS] + [q[FINGER_JOINTS[0]], q[FINGER_JOINTS[0]]]
        mujoco.mj_kinematics(model, data)
        poses = urdf.link_poses(q)
        for body in bodies:
            bid = model.body(body).id
            worst_pos = max(worst_pos, float(np.linalg.norm(data.xpos[bid] - poses[body][:3, 3])))
            rot = data.xmat[bid].reshape(3, 3).T @ poses[body][:3, :3]
            angle = np.arccos(np.clip((np.trace(rot) - 1) / 2, -1.0, 1.0))
            worst_rot = max(worst_rot, float(angle))
    # mj_saveLastXML 写四元数时保留 6 位有效数字，姿态会有 ~1e-6 rad 的舍入误差。
    if worst_pos > 1e-6 or worst_rot > 1e-5:
        errors.append(f"FK 不一致：位置 {worst_pos:.3g} m，姿态 {worst_rot:.3g} rad")
    print(
        f"自检：nq={model.nq} nu={model.nu} nmesh={model.nmesh} "
        f"总质量={float(np.sum(model.body_mass)):.3f} kg；"
        f"{samples} 组随机位形 FK 最大误差 位置 {worst_pos:.2e} m / 姿态 {worst_rot:.2e} rad"
    )
    errors += check_collisions(model, data)
    return errors


def check_collisions(model: mujoco.MjModel, data: mujoco.MjData) -> list[str]:
    """碰撞已启用，且 HOME、现场安全范围 sweep 和仿真 sweep 的每个航点都没有接触。"""
    errors: list[str] = []
    disabled = [
        model.body(int(model.geom_bodyid[g])).name
        for g in range(model.ngeom)
        if model.geom_bodyid[g] != 0 and (model.geom_contype[g] == 0 or model.geom_conaffinity[g] == 0)
    ]
    if disabled:
        errors.append(f"这些 body 的几何体未启用碰撞：{disabled}")
    poses = [("HOME 夹爪闭合", HOME, 0.0), ("HOME 夹爪全开", HOME, GRIPPER_LIMITS[1])]
    poses += [(f"安全范围 {w.joint} {w.waypoint}", w.target, 0.0) for w in range_sweep_plan()]
    poses += [(f"仿真范围 {w.joint} {w.waypoint}", w.target, 0.0) for w in range_sweep_plan(SIM_SWEEP_LIMITS)]
    for label, arm, gripper in poses:
        found = pose_contacts(model, data, arm, gripper)
        if found:
            errors.append(f"{label} 有接触：{summarize(found)}")
    print(f"碰撞自检：{len(poses)} 个姿态（HOME + 安全范围和仿真范围 sweep 航点）{'无接触' if not errors else '有接触'}")
    return errors


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--check", action="store_true", help="只自检，不重新生成")
    args = parser.parse_args(argv)
    if not args.check:
        tree = build_robot(compile_urdf(URDF, MESH_DIR))
        MJCF_DIR.mkdir(parents=True, exist_ok=True)
        with ROBOT_XML.open("wb") as handle:
            handle.write(b"<!-- Generated by scripts/urdf_to_mjcf.py from assets/urdf/carm_a3t.urdf; do not edit -->\n")
            tree.write(handle, encoding="utf-8", xml_declaration=False)
        SCENE_XML.write_text(SCENE_TEMPLATE, encoding="utf-8")
        print(f"已生成 {ROBOT_XML.relative_to(ROOT)}、{SCENE_XML.relative_to(ROOT)}")
    errors = check(SCENE_XML)
    for message in errors:
        print(f"FAIL: {message}", file=sys.stderr)
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
