# glb

`cvte_a3t.glb`：A3-T 的自包含可视化模型，由 MJCF 导出。

- 生成：`python scripts/mjcf_to_glb.py`。依赖 `trimesh`，见 pyproject 的 `tools` 可选依赖。
- 姿态：零位（所有关节为 0，即厂商定义的折叠姿态）；`--pose home` 可导出 HOME 姿态。
- 结构：
  - 10 个 body 节点：`base_link`、`link1`–`link6`、`gripper_base`、`gripper_right`、`gripper_left`。节点变换是相对父 body 的位姿；
  - 10 个网格挂在各自 body 节点下，颜色取 MJCF 中 geom 的 rgba。
- 关节：6 个关节都绕所在 body 节点的局部 z 轴转动，查看器可按关节角旋转对应节点。

检查（2026-11-26，mujoco 4.0.1 + trimesh 5.2.2）：

```text
uv run --with pygltflib python -c "...GLTF2().load('assets/glb/cvte_a3t.glb')..."
size=8059344 nodes=20 meshes=10 scenes=1
```

网格来自厂商 STL，不随仓库公开（`.gitignore`）；需要时按 `assets/README.md` 下载厂商文件后本地重新生成。
