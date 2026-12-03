# vr_teleoperation

VR 遥操（验收第 13、14 项）。

**状态：暂缓。** 2026-11-26 项目方确认，本轮先以主从同构遥操（`../homomorphic_control/`）交付，VR 后续接入。
验收报告中第 13 项标"阻塞"，原因如上；第 14 项先给出 MDH 与正运动学验证，rotation、scale、t_ee 待 VR 接入后标定。

已知条件：
- 现场头显：Quest 3；VR 端代码在公司 GitLab。
- Forge 侧输入消息：`forge_msgs.TeleopObservation`（左右手柄、头显位姿和按键）。
- 参数模板：`config/vr.example.yaml`。

接入计划：VR 端输出 `TeleopObservation` → 逆运动学节点（URDF / MDH）→ `JointCommand` → 本仓 robot 节点或 `mujoco_sim`，先仿真后真机。
