# cvte_a3t 验收报告

- 验收日期：2026-11-28
- 验收对象：CVTE A3-T 智能柔性机械臂。6 轴加平行夹爪；控制器 A3_DM86_T，固件 1.0.260819。
  - 现场 4 台臂组成两对主从。
  - 主从同构控制以右侧一对交付：主臂 101，从臂 104。
- 源码仓：`PhyAgentOS/adapter-robot-CVTE-A3T`，PR #1（分支 `cvte-a3t-adapter`，提交 `72225ef`）。
- 验收实例：本仓根目录即交付包 `robots/cvte_a3t/`。采用适配器分发布局，与 `adapter-robot-nexform-litearm` 一致。
  - 2026-11-28 在测试主机 A3T（Ubuntu 24.04）上复验。
  - 复验对象是提交 `72225ef` 的 `git archive` 干净副本，并按 `assets/README.md` 放入厂商文件。
  - 本报告所在提交只新增本文件及链接，不改代码和配置。

## 结论

总体状态：blocked

说明：
- 16 项必需路径全部存在。
- 15 项中 13 项为 `✓`；第 13 项和第 14 项为 `○`，原因是 VR 遥操作按项目约定暂缓；没有 `✗` 项。
  - 第 13 项：VR 遥操作。
  - 第 14 项：rotation、scale、tee 三个参数。
- 按规则，总体状态为 blocked。
- 2026-11-26 项目方确认本轮先以主从同构遥操作交付，VR 后续接入，2026-11-28 再次确认。
- 其余各项都有直接证据：离线项在 2026-11-28 全部重跑；真机项见 2026-11-26、27 的测试记录和录像。

## 路径结构验证

目标路径：`robots/cvte_a3t`（即本仓根目录，见 `README.md` 末节"目录结构与管理规则"）

- [✓] `README.md`：按接入手册写满 13 节，包括型号、资产、关节、末端、SDK、Dora、仿真/真机 workflow、同构与 VR、VR 参数、安全、已知限制，并附目录结构。
- [✓] `assets/urdf`：只放 `README.md`。厂商 URDF `carm_a3t.urdf` / `carm_a3t.csv` 按项目决定不入库，获取与放置步骤见 `assets/README.md`，哈希见 `assets/SHA256SUMS`。
- [✓] `assets/mjcf`：`cvte_a3t.xml`（position 执行器、重力补偿、夹爪腱，碰撞已开启）和 `scene.xml`，均由 `scripts/urdf_to_mjcf.py` 生成。
- [✓] `assets/glb`：只放 `README.md`。`cvte_a3t.glb` 由 `scripts/mjcf_to_glb.py` 从厂商网格导出，不入库。本次复验重新生成：8.06 MB，20 nodes / 10 meshes / 1 scene。
- [✓] `assets/meshes`：只放 `README.md`。10 个厂商 STL 不入库，放置步骤见 `assets/README.md`。
- [✓] `config/robot.example.yaml`：驱动配置示例，包括 IP、角色、控制模式、现场安全范围、限速。
- [✓] `config/vr.example.yaml`：MDH 参数，以及 rotation / scale / `t_ee` 模板。后三项标注"未标定"。
- [✓] `config/calibration`：`README.md`，即标定归档约定。目前没有现场标定结果。
- [✓] `examples/01_sdk_tests`：`read_state.py`、`move_single_joint.py`、`gripper_open_close.py`、`joint_range_sweep.py`、`move_home.py`、`_sdk_common.py`、README、`validation_output/`。
- [✓] `examples/02_dora_tests`：`state_print.py`、`dataflow.yaml`（FakeCArm）、`dataflow.real.yaml`（真机）、README。
- [✓] `examples/03_workflows/sim_basic_motion`：`offline_sweep.py`、`joint_sweep.py`、`test_action_source.py`、`video_writer.py`、`simulator.yaml`、`simulator_video.yaml`、3 套 dataflow、`validation_output/`。
- [✓] `examples/03_workflows/real_basic_motion`：`dataflow.real.yaml`。与仿真 workflow 共用 `test_action_source.py`，驱动换成真机。
- [✓] `examples/03_workflows/homomorphic_control`：`master_trajectory.py`、`safety_clip.py`、`state_recorder.py`、`compare_homomorphic.py`、`sim_viewer.py`、`dataflow.{fake,sim,real}.yaml`、`validation_output/*_summary.json`。
- [✓] `examples/03_workflows/vr_teleoperation`：`README.md`，写明暂缓状态、已知条件、Forge 输入消息和参数模板位置。
- [✓] `src/robots_cvte_a3t`：`driver.py`、`config.py`、`constants.py`、`fake.py`、`main.py`、`mdh.py`、`sweep.py`、`sim_check.py`、`urdf_fk.py`。
- [✓] `scripts`：`urdf_to_mjcf.py`、`mjcf_to_glb.py`、`urdf_to_mdh.py`、`cvte_a3t_stability_check.py`、`derive_sim_sweep_range.py`、`build_dual_scene.py`、`record_cameras.py`。

结论：pass（16/16，`required robot path layout ok`）

## 逐项验收

1. [✓] 厂商资料和资产文件已归档。原因/证据：
   - 按项目决定，厂商模型（URDF、10 个 STL）、图纸和手册不随仓库公开。仓库保留：
     - 获取链接和放置步骤，见 `assets/README.md`：CArm 用户文档中心、`cvte-robotics/pycarm` 提交 `126fbbe`、carm_demo、carm_grasp、产品官网；
     - 第三方说明 `THIRD_PARTY_NOTICES.md`；
     - 哈希台账 `assets/SHA256SUMS`：URDF、CSV、10 个 STL，共 12 个文件。
   - 原始资料在测试主机本地归档于 `vendor/`，不入库。
   - 本次复验按 `assets/README.md` 放入文件后，`sha256sum -c` 12/12 一致。
   - 生成资产（MJCF、GLB）与源文件分开记录，生成命令见 `assets/README.md`。
2. [✓] joint 数量、名称、顺序、单位、限位、零位、正方向已记录。原因/证据：`docs/joint_table.md`，内容如下。
   - 关节：6 个旋转关节 `joint1`…`joint6` 加夹爪 `gripper`。夹爪量为两指总开口，单位 m。
   - 顺序：Forge 的 JointState / JointCommand 按上述顺序。
   - 单位：rad / m。
   - 限位：分 URDF、控制器、手册、现场安全范围、仿真 sweep 范围五类。
     - 控制器限位来自 2026-11-26 读取 4 台控制器，与 URDF 完全一致。
     - 手册 J4 写 ±153°，与控制器 ±90° 不一致，以控制器为准。
   - 零位与 HOME：零位为厂商定义的折叠姿态；HOME 为 `[0, 90, −60, 55, 0, 0]°`。
     - 4 台控制器各 21 组姿态下，控制器正运动学与 URDF 法兰一致（≤ 0.011 mm / 0.0013°），说明零位定义相同。
   - 正方向：按右手定则，附 HOME 下的直观描述。真机第 4 项各关节 +0.05 rad 方向全部正确。
3. [✓] SDK 最小测试可读取状态。原因/证据：
   - 命令：`examples/01_sdk_tests/read_state.py`，只读，2026-11-26 覆盖 4 台。
   - 状态推送 48.4–48.8 Hz，数值全部有效。
   - 控制器限位与 URDF 一致。
   - 控制器正运动学（`tool0`）对比 URDF 法兰，21 组姿态误差 0.011 mm / 0.0013°。
4. [✓] SDK 最小测试可安全下发单关节动作。原因/证据：
   - 命令：`move_single_joint.py --execute`。
   - 方式：逐关节 +0.05 rad，用 PVT 3 s 到达，再 3 s 回原位；不切换控制模式，不改速度。
   - 覆盖：104 在 11-26 测一次、11-27 带录像重做一次；103 在 11-26 测一次，带录像。每次 6/6 通过。
   - 结果：到位误差 ≤ 0.0007 rad，方向全部正确，其他关节变化 ≤ 0.0014 rad，回原位误差 ≤ 0.0027 rad。判据为 0.005 / 0.003 / 0.005 rad。
   - 测后控制器设置与测前一致。
5. [✓] 末端执行器可控制。原因/证据：
   - 命令：`gripper_open_close.py --execute`，张开 60 → 闭合 0 → 半开 30 mm，重复 3 轮。
   - 覆盖：104 在 11-26、11-27 各测一次；103 测一次。每次 9/9 通过。
   - 结果：张开 59.96–60.0 mm，半开 29.9–30.0 mm，闭合读数 0.4–0.9 mm（两指已接触）。判据为 ±2 mm。
   - 驱动对外提供 Forge `gripper`（两指总开口，m）：POSITION 模式经 `track_joint` 的夹爪字段下发，MIT 模式经 `set_eeff` 下发。同构控制真机运行时用的是 MIT 通道，夹爪跟随正常。
6. [✓] 仿真模型可加载，joint 顺序和运动方向正确。原因/证据：
   - 加载：MuJoCo 4.0.1 加载 `assets/mjcf/cvte_a3t.xml` 与 `scene.xml`，nq=8、nu=7（`joint1`…`joint6` + `gripper` 腱执行器）。本次复验通过。
   - 正运动学：`urdf_to_mjcf.py` 用 300 组随机姿态与 URDF 对比，误差 4.4e-7 m / 1.6e-6 rad。
   - 方向：`offline_sweep.py` 的 7 项方向检查（各关节 +0.05 rad，与真机第 4 项相同）全部正确。
   - 碰撞：已开启，`urdf_to_mjcf.py --check` 自检 41 个姿态无接触。
7. [✓] 仿真中所有 joint 可完成最小角度、最大角度、归零测试。原因/证据（本次复验全部重跑）：
   - 离线：`offline_sweep.py` 30/30。
     - 内容：HOME 加 6 个关节 × 最小/最大/归零，加夹爪 3 段，加 7 项方向检查。
     - 方式：平滑插值，20 deg/s。全程无接触。
   - Dora：`dataflow.example.yaml`（joint_sweep → mujoco_sim）23/23。
     - 20 段关节到位误差 ≤ 0.00016 rad，另有 3 段夹爪。
     - 每收到一帧状态都复算一次接触，全程无接触。
   - 稳定性：`cvte_a3t_stability_check.py --seconds 30 --amplitude 0.2` 通过。无 NaN/Inf、无 MuJoCo 告警、无接触；动态跟踪误差 ≤ 0.038 rad，保持误差 0。
   - "最小/最大"的取值：仿真 sweep 范围 `SIM_SWEEP_LIMITS_DEG`。
     - 这个范围按现场遥操作在用的关节行程和工作面最低点推导：J1 ±167、J2 3~120、J3 −177~−30、J4 ±87、J5 −80~90、J6 ±159°。
     - URDF 全限位中有姿态会撞台面或自身碰撞：J2 177°、J3 ≈ 0°、J5 −92°。这已由单元测试中的反例证实，所以全限位不作为 sweep 端点。
   - 仿真录像：`recordings/sim/2026-11-27_sim_work_sweep/overview.mp4`，170 s，按《Robots清单》提交。
8. [✓] 真机中所有 joint 可完成安全范围内的最小角度、最大角度、归零测试。原因/证据：
   - 命令：`joint_range_sweep.py --execute`，2026-11-26。104、103 各 20/20 段通过。
   - 流程：低速回 HOME → 逐关节最小/最大/归零 → 回测前姿态。平均速度 ≤ 10°/s，每段 ≥ 3 s，PVT 同步。
   - 现场安全范围：J1 ±30、J2 75~95、J3 −90~−55、J4 20~85、J5 ±60、J6 ±90°。
     - 这个范围避开了台面、分拣纸箱和相邻臂。
     - J2、J3、J4 的 0° 不在安全范围内，"归零"取 HOME。
   - 结果：航点到位误差 ≤ 0.0007 rad，回测前姿态 ≤ 0.0019 rad。判据为 0.01 rad。
   - 预检：路径上指尖离安装面要求 ≥ 10 cm；按卷尺值重算，实际最低约 14.8 cm。
   - 录像：三路，见 `recordings/real/2026-11-26_104_joint_range_sweep/`、`2026-11-26_103_joint_range_sweep/`。
9. [✓] Forge robot driver 可稳定读取状态并下发动作。原因/证据：
   - 驱动 `src/robots_cvte_a3t/driver.py` 实现 `BaseRobotDriver`：
     - 后台线程以 50 Hz 流式下发 `track_joint`；
     - 命令裁剪到"控制器限位 − 0.05 rad"与现场安全范围的交集；
     - 启动时已在范围外的关节不主动拉回；
     - 主臂可切拖动模式；断开时恢复控制器原设置。
   - 离线（本次复验）：pytest 66/66；FakeCArm 的 Dora 测试 501/501 帧，最大跟踪误差 0.0084 rad。
   - 真机：104 于 2026-11-27 跑 `02_dora_tests/dataflow.real.yaml`，50 Hz 501/501 帧，无报错，最大跟踪误差 0.035 rad，录像 `2026-11-27_104_dora_node/`。同构控制真机运行 90 s 稳定（见第 12 项）。
10. [✓] Dora 节点测试通过。原因/证据：
    - `examples/02_dora_tests/dataflow.yaml`（FakeCArm）：本次复验 501/501 帧，0 Traceback / NaN / Inf / QACC。
    - `dataflow.real.yaml`（真机 104，2026-11-27）：501/501 帧，无报错。
11. [✓] 仿真 workflow 和真机 workflow 均可运行。原因/证据：
    - 仿真：`sim_basic_motion/dataflow.test_action_source.yaml`（test_action_source → mujoco_sim）。本次复验跑 20 s，50 Hz 1001/1001 帧，最大跟踪误差 0.044 rad，无报错。
    - 真机：`real_basic_motion/dataflow.real.yaml`，同一个动作源驱动 104，2026-11-27。
      - HOME 附近 ±0.1 rad，15 s，751/751 帧，最大跟踪误差 0.070 rad，无报错。
      - 录像 `2026-11-27_104_real_basic_motion/`。
12. [✓] 同构控制在仿真和真机中姿态一致。原因/证据：
    - 设置：主臂 101 用 `--control-mode teach` 切到拖动模式，断开时恢复 POSITION。跟随范围为控制器限位内缩 0.05 rad。
    - 仿真（`dataflow.sim.yaml`，60 s）：延迟 80 ms，误差中位数 0.0011 rad。
    - 真机（`dataflow.real.yaml`，101 → 104，MuJoCo 同时跟随，90 s，2026-11-27）：
      - POSITION 模式：静止误差中位数 0.0004 rad，结束时主从相差 < 0.1°。
      - 按现场遥操作设置重跑（MIT 模式、只在启动对齐时逼近一次、限速 3 rad/s）：延迟 90 ms，运动中误差中位数 0.038 rad；仿真同时跟随，误差中位数 0.006 rad。
    - 离线 fake（本次复验）：从臂延迟 40 ms，仿真延迟 80 ms。
    - 汇总：`homomorphic_control/validation_output/homomorphic_{sim,real,fake}_summary.json`。
    - 录像：`2026-11-27_101_homomorphic_sim/`、`2026-11-27_101_104_homomorphic_real_mit/`。真机视频按《Robots清单》提交。
    - MIT 模式下受重力的关节有约 3.4° 静态下沉；需要静态精度时用 POSITION，见 `README.md` §13。
13. [○] VR 遥操作在仿真和真机中方向、缩放、末端姿态符合预期。原因/证据：按项目约定暂缓。
    - 2026-11-26 项目方确认本轮先以主从同构遥操作交付，VR 后续接入；2026-11-28 再次确认。
    - 现场 Quest 3 头显和公司 GitLab 上的 VR 端代码尚未接入，所以无法验证方向、缩放和末端姿态。
    - 已提供 `examples/03_workflows/vr_teleoperation/README.md`（状态、已知条件、Forge 输入 `forge_msgs.TeleopObservation`）和参数模板 `config/vr.example.yaml`。
14. [○] MDH、rotation、scale、tee 已记录来源、标定方法和验证结果。原因/证据：部分完成，阻塞在 VR。
    - MDH 已完成：
      - 来源：厂商 URDF。
      - 方法：`scripts/urdf_to_mdh.py`，Craig MDH，处理了 J2/J3/J4 平行轴。
      - 验证：与 URDF 正运动学在随机 2000 组姿态下误差 2.4e-12 m / 4.7e-8 rad；本次复验 200 组为 2.39e-12 m / 4.71e-8 rad。URDF 与控制器正运动学在 4 台各 21 组姿态下误差 ≤ 0.011 mm / 0.0013°。
      - 记录于 `docs/mdh.md` 和 `config/vr.example.yaml`。
    - rotation（手柄到底座）、scale（位移缩放）、`t_ee`（工具点外参）属于 VR 遥操作参数，随 VR 暂缓，尚未标定。`config/vr.example.yaml` 中为模板值，并注明"未标定"。
    - 末端坐标的等价关系：控制器 `tool0` = URDF `gripper_base`，即法兰（1 号工具偏移为零）；`tee` / `t_ee` 指工具点相对法兰的外参。
    - 卷尺测得的指尖位置（法兰外 0.152–0.159 m）只用于安全核算，不作为 `t_ee`。
15. [✓] 所有资产、代码、配置、参数和示例均已提交并记录使用方式。原因/证据：
    - 已提交 PR #1（`kolokedaer:cvte-a3t-adapter`，提交 `72225ef`，85 个文件），包括：
      - 驱动源码、配置示例；
      - 参数：关节表、MDH、现场安全范围、仿真 sweep 范围；
      - 示例：SDK、Dora、4 个 workflow；
      - 脚本、66 项单元测试、文档。
    - 依赖用 `uv.lock` 锁定，`uv lock --check` 和 `uv build` 通过。
    - 路径结构 16/16；测试主机工作区与提交一致，无未提交改动。
    - 使用方式：`README.md`（13 节）、各示例目录 README、`docs/validation.md`。
    - 不入库的内容：厂商模型、图纸、手册，以及由厂商网格导出的 GLB，这是项目决定。
      - 获取链接、放置步骤、哈希和重建命令见 `assets/README.md`。
      - 本次复验在干净副本上按这些步骤完整复现：哈希 12/12、MJCF 自检、GLB 重建、仿真与 Dora 测试全部通过。
    - 仿真视频和真机视频按《Robots清单》另行提交，目录见 `recordings/README.md`。

## 失败 / 阻塞项

- 没有 `✗` 项。
- 第 13 项 `○`：VR 遥操作按项目约定暂缓。待接入 Quest 3 和公司 VR 端代码后，在仿真和真机中验证方向、缩放、末端姿态。
- 第 14 项 `○`：MDH 已完成并验证；rotation、scale、`t_ee` 需随 VR 接入在现场标定。

## 已执行验证（2026-11-28 复验）

环境：
- 测试主机 A3T：Ubuntu 24.04、Python 3.12.3、MuJoCo 4.0.1、mujoco_sim 2.0.2、dora-rs / dora-rs-cli 1.0.1。
- 依赖由 `uv sync --frozen` 安装到仓库 `.venv`。SKILL 中 WSL 加 `forge_runtime` 的 Dora 命令，在本仓对应为该 `.venv` 中的 `dora run`。A3T 为原生 Ubuntu，不经 WSL。

对象：提交 `72225ef` 的 `git archive` 干净副本，加上按 `assets/README.md` 放入的厂商文件。

真机项本次未重跑，证据见上文各项，完整记录见 `docs/validation.md`。

| 检查 | 命令 | 结果 |
|---|---|---|
| 提交状态 | `git rev-parse HEAD`、`git status` | 工作区 = `72225ef`，无未提交改动 |
| 路径结构 | SKILL 路径检查脚本 | `required robot path layout ok`（16/16） |
| 厂商文件 | `sha256sum -c SHA256SUMS` | 12/12 OK |
| MJCF 自检 | `python scripts/urdf_to_mjcf.py --check` | 41 个姿态无接触 |
| GLB | `python scripts/mjcf_to_glb.py` | 8.06 MB，20 nodes / 10 meshes / 1 scene |
| MuJoCo 加载 | `mujoco.MjModel.from_xml_path(...)` | `cvte_a3t.xml`、`scene.xml` 通过，nu=7 |
| 单元测试 | `python -m pytest -q` | 66 passed |
| 稳定性 | `python scripts/cvte_a3t_stability_check.py --seconds 30 --amplitude 0.2` | pass：136.6 倍实时，无 NaN/Inf、无告警、无接触；动态跟踪误差 0.038 rad，保持误差 0 |
| 离线 sweep | `python examples/03_workflows/sim_basic_motion/offline_sweep.py` | 30/30，无接触 |
| MDH | `python scripts/urdf_to_mdh.py --check 200` | 2.39e-12 m / 4.71e-8 rad |
| Dora：FakeCArm 节点 | `dora run examples/02_dora_tests/dataflow.yaml` | 501/501 帧，最大跟踪误差 0.0084 rad，0 Traceback / NaN / Inf / QACC |
| Dora：test_action_source → mujoco | `dora run dataflow.test_action_source.yaml` | 50 Hz，1001/1001 帧，最大跟踪误差 0.044 rad，无报错 |
| Dora：joint_sweep → mujoco | `dora run dataflow.example.yaml` | 23/23，到位误差 ≤ 0.00016 rad，逐帧复算接触，无接触 |
| Dora：同构控制 fake | `dora run dataflow.fake.yaml`，再跑 `compare_homomorphic.py` | 从臂延迟 40 ms、仿真延迟 80 ms；关节误差最大 0.0099 / 0.0045 rad |
| 打包 | `uv lock --check`、`uv build` | 通过，生成 wheel 和 sdist |

## 风险与后续

- **VR**：第 13 项和第 14 项中的 rotation / scale / `t_ee` 标定，待接入 Quest 3 和公司 VR 端代码后完成。
- **安全范围较窄**：现场安全范围用于程序自动下发的动作，是为验收逐关节确认的，范围较窄（例如 J2 只有 75~95°）。以后用于自主运行（如接入模型）前，需要现场重新确认再放宽。同构遥操作按控制器限位跟随，由拖动的人负责避碰。
- **MIT 模式静态精度**：受重力的关节约有 3.4° 下沉；需要静态精度时用 POSITION 模式（静止误差 0.0004 rad）。
- **关节无抱闸**：下使能、按急停或断电都会让臂失去保持力而下坠。驱动不调用下使能接口；测试时须有人守急停，并确认臂下无人无物。
- **仿真模型与现场的差异**：现场手指外形改过，仿真用厂商标准手指。仿真夹爪行程 0.074 m，控制器为 0.077 m。仿真碰撞不含分拣纸箱、相邻臂和腕部相机，这些靠现场安全范围保证。见 `README.md` §13。
- **左侧一对未跑同构控制**：主从同构控制只验证了右侧一对（101 → 104）。左从臂 103 完成了第 3、4、5、8 项，左主臂 102 完成了第 3 项；左侧一对没有跑同构控制，验收只要求一对。
- **复现需要厂商文件**：厂商文件须从 CArm 用户文档中心下载（需登录）。复现前请按 `assets/README.md` 放置并校验哈希。
