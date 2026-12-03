# Changelog

## 0.1.0（未发布）

- Forge robot driver `robots_cvte_a3t`：
  - 基于 pycarm，后台线程以 50 Hz 流式下发 `track_joint`，对目标限速和逼近；
  - 主臂只读；默认不改控制器持久设置，可选切到 MIT 模式，断开时恢复原模式；
  - CLI：`robot-cvte-a3t probe | run`，支持 `--fake`。
- 仿真资产：由厂商 URDF 生成 MJCF（position 执行器、重力补偿、夹爪 tendon）和 GLB（带连杆层级）。
- 由 URDF 推导 MDH，支持平行轴，并与 URDF、控制器正运动学一致性验证。
- 示例：
  - SDK 测试：只读、单关节、夹爪、安全范围 sweep；
  - Dora 节点测试；
  - 仿真、真机基础动作和同构控制 workflow；
  - 仿真录像与相机录像工具。
- 验证记录：`docs/validation.md`。

### 2026-11-27：仿真改用现场安全范围并启用碰撞

起因：上一版仿真视频里，关节按 URDF 全限位运动，臂体又没有碰撞，出现了穿过台面和自身的画面。

- 现场安全范围移到 `constants.SAFE_LIMITS_DEG`，真机第 8 项、仿真 sweep、稳定性检查、测试动作源共用；
  真机 sweep 的计划改由 `robots_cvte_a3t.sweep` 生成，与修改前逐段一致（已核对 20 段）。
- 仿真模型启用碰撞：臂对地面、不相邻连杆之间；只排除底座与 link1 的凸包伪接触和两指互碰。
  所有仿真测试出现任何接触都判失败；`scripts/urdf_to_mjcf.py` 自检增加碰撞检查。
- Dora 仿真 sweep 与真机同节奏（≤ 10 deg/s，每段 ≥ 3 s，平滑插值），重录仿真视频。
- 驱动新增 `safe_limits`（默认 `site`）：命令裁剪到 (控制器限位 − limit_margin) ∩ 安全范围；
  启动时已在范围外的关节不会被主动拉回，只接受朝范围内的命令。
- 同构控制：新增 `safety_clip` 节点，仿真从臂与真机从臂按同一范围跟随；误差统计以裁剪后的主臂姿态为参考。

### 2026-11-27：真机第 9–12 项

- 主臂 `--control-mode teach`：连接后切到拖动模式，断开时恢复原模式（与 lerobot-a3 主臂遥操一致）；主臂仍不收任何运动命令。
- 从臂新增命令行参数 `--safe-limits`、`--max-joint-speed`、`--approach-once`（只在启动对齐时逼近一次）。
- 同构遥操改为与主臂自身限位一致（控制器限位内缩 0.05 rad），从臂设置与 lerobot-a3 一致：MIT、只逼近一次、限速 3 rad/s。
- 新增 `examples/01_sdk_tests/move_home.py`（低速回 HOME，预检指尖高度）。
- 新增 `sim_viewer` 节点：在桌面窗口实时显示仿真从臂。
- 真机完成第 9–12 项，并带录像重做 104 的第 4、5 项，结果见 `docs/validation.md`。
- 厂商文件（模型、图纸、手册）按项目决定不随仓库公开，仓库只保留获取链接（`assets/README.md`、`THIRD_PARTY_NOTICES.md`）。
- 仿真 sweep 改用按 lerobot-a3 关节行程和工作面最低点推导的范围（`SIM_SWEEP_LIMITS_DEG`，`scripts/derive_sim_sweep_range.py`），夹爪能下到台面附近；
  离线 sweep 也改为平滑插值；计划在"归零"不落在 HOME 时补一段回 HOME（真机计划不受影响，已核对）；重录仿真视频。

### 2026-11-28：验收报告

- 新增 `docs/acceptance_report.md`：按《Robots接入验收》的 15 项清单逐项给出结论和证据；在提交 `72225ef` 的干净副本上重跑了全部离线检查，真机项引用 2026-11-26、27 的记录。总体状态 blocked（第 13 项 VR 暂缓，第 14 项 rotation、scale、t_ee 待 VR 标定）。
