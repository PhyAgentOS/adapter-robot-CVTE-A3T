#!/usr/bin/env python3
"""由 MJCF 生成自包含的可视化模型 assets/glb/cvte_a3t.glb，保留连杆层级。

- 每个 body（base_link、link1–6、gripper_base、两根手指）生成一个节点，
  节点变换是该 body 相对父 body 的位姿（取 --pose 指定的姿态，默认零位）；
- 网格挂在所属 body 节点下，颜色取 MJCF 中 geom 的 rgba；
- 六个关节都绕所在 body 节点的局部 z 轴转动，查看器可按关节角旋转对应节点。

依赖 trimesh（仅离线生成用，见 pyproject 的 tools 可选依赖）。

用法（仓库根目录）：
    python scripts/mjcf_to_glb.py
    python scripts/mjcf_to_glb.py --pose home
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import mujoco
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from robots_cvte_a3t.constants import HOME  # noqa: E402

MJCF = ROOT / "assets" / "mjcf" / "cvte_a3t.xml"
OUTPUT = ROOT / "assets" / "glb" / "cvte_a3t.glb"


def _pose(pos: np.ndarray, mat: np.ndarray) -> np.ndarray:
    out = np.eye(4)
    out[:3, :3] = np.asarray(mat, dtype=float).reshape(3, 3)
    out[:3, 3] = pos
    return out


def build_scene(mjcf: Path, pose: str) -> tuple[trimesh.Scene, int, int]:
    model = mujoco.MjModel.from_xml_path(str(mjcf))
    data = mujoco.MjData(model)
    if pose == "home":
        data.qpos[: len(HOME)] = HOME
    mujoco.mj_forward(model, data)

    world = {b: _pose(data.xpos[b], data.xmat[b]) for b in range(model.nbody)}
    scene = trimesh.Scene(base_frame="world")
    for body in range(1, model.nbody):
        parent = int(model.body_parentid[body])
        parent_name = "world" if parent == 0 else model.body(parent).name
        local = np.linalg.inv(world[parent]) @ world[body]
        scene.graph.update(frame_from=parent_name, frame_to=model.body(body).name, matrix=local)

    meshes = 0
    for geom in range(model.ngeom):
        if model.geom_type[geom] != mujoco.mjtGeom.mjGEOM_MESH or model.geom_dataid[geom] < 0:
            continue
        mesh_id = int(model.geom_dataid[geom])
        va, vn = model.mesh_vertadr[mesh_id], model.mesh_vertnum[mesh_id]
        fa, fn = model.mesh_faceadr[mesh_id], model.mesh_facenum[mesh_id]
        mesh = trimesh.Trimesh(
            vertices=np.array(model.mesh_vert[va : va + vn], dtype=float),
            faces=np.array(model.mesh_face[fa : fa + fn], dtype=np.int64),
            process=False,
        )
        rgba = np.clip(np.asarray(model.geom_rgba[geom]) * 255, 0, 255).astype(np.uint8)
        mesh.visual.vertex_colors = np.tile(rgba, (len(mesh.vertices), 1))
        body = int(model.geom_bodyid[geom])
        local = np.linalg.inv(world[body]) @ _pose(data.geom_xpos[geom], data.geom_xmat[geom])
        name = model.geom(geom).name or f"{model.body(body).name}_mesh{meshes}"
        scene.add_geometry(mesh, node_name=name, geom_name=name, parent_node_name=model.body(body).name, transform=local)
        meshes += 1
    return scene, model.nbody - 1, meshes


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--mjcf", type=Path, default=MJCF)
    parser.add_argument("--output", type=Path, default=OUTPUT)
    parser.add_argument("--pose", choices=("zero", "home"), default="zero", help="导出姿态，默认零位")
    args = parser.parse_args(argv)
    scene, bodies, meshes = build_scene(args.mjcf, args.pose)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_bytes(scene.export(file_type="glb"))
    print(
        f"mujoco {mujoco.__version__}, trimesh {trimesh.__version__}：{bodies} 个 body 节点，{meshes} 个网格，"
        f"姿态 {args.pose} -> {args.output.relative_to(ROOT)}（{args.output.stat().st_size} 字节）"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
