# 03_workflows

| 目录 | 内容 | 验收项 | 状态 |
|---|---|---|---|
| `sim_basic_motion/` | MuJoCo 仿真：离线 sweep、Dora sweep（与真机第 8 项同一计划和安全范围）、test_action_source 链路；碰撞已启用 | 6、7、11（仿真） | 已通过 |
| `real_basic_motion/` | 真机基础动作：test_action_source → robot（104） | 11（真机） | 已通过（2026-11-27） |
| `homomorphic_control/` | 同构控制：主臂 101 → 从臂 104 + MuJoCo 同时跟随，两路都只在现场安全范围内跟随（`safety_clip`）；离线版用模拟主臂 | 12 | 已通过：离线、仿真、真机（2026-11-27） |
| `vr_teleoperation/` | VR 遥操 | 13、14 | 暂缓，见目录 README |

共同约定：
- 在各目录下运行，`PATH` 指向仓库 `.venv/bin`（提供 `python`、`dora`、`mujoco_sim`、`robot-cvte-a3t`）；
- 仿真加 `MUJOCO_GL=egl`；
- 所有运动都在现场安全范围内（`robots_cvte_a3t.constants.SAFE_LIMITS_DEG`）：仿真命令由各节点裁剪，真机命令由驱动裁剪；
- 真机运行前：推理已停止、网页控制台已关闭、现场有人守急停、从臂周围清空，同时用 `scripts/record_cameras.py` 录像；
- 结果写入各目录的 `validation_output/`，汇总见 `docs/validation.md`。
