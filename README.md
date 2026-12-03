# CVTE A3-T 接入 PhyAgentOS

把 CVTE A3-T 6 轴机械臂（带夹爪）接入 PhyAgentOS 的 Forge 2.x / Dora 1.x。本仓提供：
- Forge robot driver；
- 仿真资产；
- SDK 与 Dora 测试；
- 端到端 workflow。

开发规范以《Robot接入手册》为准，验收以《Robots接入验收》为准，逐项证据见 [`docs/validation.md`](docs/validation.md)，验收报告见 [`docs/acceptance_report.md`](docs/acceptance_report.md)。

> **状态（2026-11-26）**
>
> | 状态 | 验收项 |
> |---|---|
> | 已有证据 | 仿真第 6、7 项与第 11 项仿真部分；SDK 真机第 3、4、5、8 项；驱动与 Dora 离线测试（第 9、10、12 项的离线部分）；MDH 推导与验证 |
> | 待测 | 真机 workflow（第 9–11 项真机部分）、真机同构控制（第 12 项） |
> | 暂缓 | 第 13 项 VR，按项目方意见暂缓 |

## 1. 机器人型号与构型

| 项 | 值 |
|---|---|
| 型号 | CVTE A3-T（控制器报告 `A3_DM86_T`，固件 1.0.260819） |
| 构型 | 6 轴旋转关节串联臂，J2、J3、J4 三轴平行；末端为两指电动夹爪 |
| Forge 关节 | `joint1` … `joint6`（rad）、`gripper`（两指总开口，m） |
| 通信 | 每台臂内置控制器，网口 WebSocket，端口 8090；厂商 SDK pycarm（包名 `carm`） |
| 现场配置 | 两对主从。主臂 101（右）、102（左），拖动示教；从臂 104（右）、103（左） |

## 2. 资产文件

| 路径 | 内容 | 类别 |
|---|---|---|
| `assets/urdf/carm_a3t.urdf`、`carm_a3t.csv` | 厂商 URDF 与参数表 | 厂商源文件（原件副本） |
| `assets/meshes/` | URDF 引用的 10 个 STL | 厂商源文件（原件副本） |
| `assets/mjcf/cvte_a3t.xml`、`scene.xml` | MuJoCo 模型与场景 | 生成：`python scripts/urdf_to_mjcf.py` |
| `assets/glb/cvte_a3t.glb` | 可视化模型，带连杆层级 | 生成：`python scripts/mjcf_to_glb.py` |
| `assets/SHA256SUMS` | 厂商源文件校验和 | `sha256sum -c` |

- 来源：CVTE 的 [CArm 用户文档中心](https://cvte-bot.feishu.cn/wiki/GyGbwKeWMiqEfDk80QXc9zeCnjf)（飞书，需登录）→ A3-T 机械臂 → 机械臂模型。
- 生成方式与自检结果见 [`assets/README.md`](assets/README.md)。
- 厂商文件（模型、图纸、手册）不随仓库公开，仓库只保留获取链接。克隆后按 [`assets/README.md`](assets/README.md) 下载放入，并用 `SHA256SUMS` 核对。

## 3. Joint 参数

- 关节：`joint1` … `joint6`，顺序 1 → 6，单位 rad，对应 SDK 的 `joints[0..5]`。
- 范围：控制器限位与 URDF 一致：J1 ±170°、J2 0~180°、J3 −180~0°、J4 ±90°、J5 ±95°、J6 ±162°。
- 现场安全范围（`constants.SAFE_LIMITS_DEG`，2026-11-26 按 A3T 现场环境确认）：J1 −30~30°、J2 75~95°、J3 −90~−55°、J4 20~85°、J5 −60~60°、J6 −90~90°。
  - 控制器只检查关节限位，不检查碰撞。全限位内的不少姿态会撞台面或撞自身（例如 J2 前倾到底、J3 接近 0°），所以真机自动动作只在安全范围内运动；仿真 sweep 用按 lerobot-a3 的关节行程和工作面高度推导的范围（见第 8 节）；
  - 驱动默认把命令裁剪到"控制器限位内缩 0.05 rad"与安全范围的交集，可在配置中改写（见第 12 节）；
  - 主从同构遥操时，从臂按控制器限位跟随，与主臂自身限位一致（见第 10 节）。
- 零位：所有关节为 0，是厂商定义的折叠姿态。常用工作姿态 HOME 为 `[0, 90, −60, 55, 0, 0]°`。
- 正方向：按右手定则绕 URDF 关节轴转动，已经仿真、真机和控制器正运动学三方核对。

完整表格、零位与正方向的直观描述见 [`docs/joint_table.md`](docs/joint_table.md)。

## 4. 末端执行器

- 两指电动夹爪，`gripper` 为两指总开口，单位 m。与 SDK `set_gripper` / `eeff_pos` 单位相同，驱动不换算。
- 范围按控制器末端配置为 0–0.077 m（URDF 为 2 × 0.037 m）。
- 从臂实测：张开 60 mm 命令读回 59.96–59.98 mm；闭合读数 0.45–0.92 mm（两指已接触）。
- 主臂闭合时读数约 −0.003 m，驱动钳到 0。
- 夹爪通道：
  - POSITION 模式下夹爪命令随 `track_joint` 下发；
  - MIT 模式下控制器忽略这个字段，驱动改用 `set_eeff`（带死区，限频 20 Hz）。

## 5. SDK 安装与连接

```bash
# Python 3.12（Ubuntu 24.04 系统自带）+ uv
uv venv --python /usr/bin/python3.12 .venv
uv pip install --python .venv/bin/python -e ".[test,tools]"
git clone https://github.com/cvte-robotics/pycarm && git -C pycarm checkout 126fbbe   # 厂商 SDK（0.1.20260731）
uv pip install --python .venv/bin/python ./pycarm
uv pip install --python .venv/bin/python dora-rs-cli==1.0.1
uv pip install --python .venv/bin/python mujoco_sim-2.0.2-py3-none-any.whl  # operator-simulator-mujoco 发布页
uv pip install --python .venv/bin/python --no-deps pyorbbecsdk2==2.1.2       # 可选：相机录像

cp config/robot.example.yaml config/robot.yaml   # 按现场修改 IP、角色
robot-cvte-a3t probe --config config/robot.yaml  # 只读探针：连接、打印一帧状态、断开
robot-cvte-a3t probe --fake                      # 不接硬件
```

注意：
- PyPI 上的 `pycarm` 是一个无关的同名包，厂商 SDK 只能从源码安装。
- 每台控制器同一时间只能被一个程序连接，测试前要先关掉推理客户端和网页控制台。
- 不要把从臂地址当作主臂使用。

## 6. SDK 最小测试

```bash
cd examples/01_sdk_tests
python read_state.py --ip 10.42.0.104 --seconds 10                 # 只读：状态、限位、推送频率、正运动学对比
python move_single_joint.py --ip 10.42.0.104 [--execute]           # 逐关节 +0.05 rad 再回原位
python gripper_open_close.py --ip 10.42.0.104 [--execute]          # 夹爪 张开 → 闭合 → 半开 × 3
python joint_range_sweep.py --ip 10.42.0.104 [--execute]           # 安全范围内逐关节 最小 → 最大 → 归零
python move_home.py --ip 10.42.0.104 [--execute]                   # 低速回 HOME（≤ 10 deg/s，预检指尖高度）
```

会动臂的脚本不加 `--execute` 时只打印计划。脚本说明见 [`examples/01_sdk_tests/README.md`](examples/01_sdk_tests/README.md)。

## 7. Dora 节点测试

```bash
cd examples/02_dora_tests
PATH="$PWD/../../.venv/bin:$PATH" env -u PYTHONPATH dora run dataflow.yaml        # FakeCArm，不接硬件
PATH="$PWD/../../.venv/bin:$PATH" env -u PYTHONPATH dora run dataflow.real.yaml   # 真机从臂 104
```

robot 节点（`robot-cvte-a3t run`）的输入输出：
- 输入 `tick` → 输出 `state`；
- 输入 `action` / `action/<source>`（稀疏 JointCommand）或 `master_state` → 从臂命令；
- 主臂用 `--role master` 运行，不下发任何运动命令。

常用参数（也可写进 `config/robot.yaml`）：

| 参数 | 用途 |
|---|---|
| `--role follower\|master` | 从臂 / 主臂 |
| `--control-mode keep\|position\|mit\|teach` | keep 不改控制器模式；其余连接时切换、断开时恢复。从臂可用 position、mit；主臂可用 teach（拖动模式） |
| `--safe-limits site\|controller` | 从臂命令范围：site 为现场安全范围（默认），controller 只用控制器限位 |
| `--max-joint-speed <rad/s>` | 从臂正常跟随的速度上限（默认 2.0，最大 3.0） |
| `--approach-once` | 只在启动对齐时慢速逼近一次；默认每次目标大跳都会重新慢速逼近 |

## 8. 仿真 workflow

```bash
cd examples/03_workflows/sim_basic_motion
python offline_sweep.py                                           # 第 6–7 项离线检查
python ../../../scripts/cvte_a3t_stability_check.py --seconds 30 --amplitude 0.2
export PATH="$PWD/../../../.venv/bin:$PATH" MUJOCO_GL=egl
env -u PYTHONPATH dora run dataflow.test_action_source.yaml       # test_action_source -> mujoco
env -u PYTHONPATH dora run dataflow.example.yaml                  # 安全范围内逐关节 sweep（与真机第 8 项同一计划）
env -u PYTHONPATH dora run dataflow.video.yaml                    # sweep 并录制仿真视频到 recordings/sim/
```

- Forge 2.x 的 `mujoco_sim` 直接接收 JointCommand，不需要 task_robot。sweep 结束后 `mujoco_sim` 不会自行退出，用 Ctrl-C 结束。
- 仿真模型启用了碰撞（臂对地面即底座安装面、不相邻连杆之间）。上面所有仿真测试中出现任何接触都判失败。
- 仿真 sweep 的范围（`constants.SIM_SWEEP_LIMITS_DEG`）按 lerobot-a3 现场遥操在用的设置推导（`scripts/derive_sim_sweep_range.py`）：
  - 在 lerobot-a3 的关节行程（J1 ±170、J2 0~180、J3 −180~0、J4 ±153、J5 ±90、J6 ±162）与控制器限位的交集内，每个关节从 HOME 尽量往外走；
  - 法兰不低于 lerobot-a3 标定的工作面最低点（0.1565 m，再留 0.010 m），仿真不碰撞；
  - 结果：J1 −167~167、J2 3~120、J3 −177~−30、J4 −87~87、J5 −80~90、J6 −159~159（deg）。J2 到 120° 时夹爪最低点离工作面约 2.6 cm。
- 仿真 sweep 用与真机第 8 项相同的计划逻辑（`robots_cvte_a3t.sweep`），速度 20 deg/s。加 `--limits safe` 改用真机第 8 项的现场安全范围。
- 仿真里没有相邻臂和纸箱，上面的范围只用于仿真；真机自动动作仍限制在现场安全范围内。

## 9. 真机 workflow

```bash
cd examples/03_workflows/real_basic_motion
PATH="$PWD/../../../.venv/bin:$PATH" env -u PYTHONPATH dora run dataflow.real.yaml   # 从臂 104，HOME 附近 ±0.1 rad，15 s
```

同时用 `python scripts/record_cameras.py --tag <测试名>` 录像，录像存到 `recordings/real/`。

## 10. 同构控制与 VR 遥操

```bash
cd examples/03_workflows/homomorphic_control
export PATH="$PWD/../../../.venv/bin:$PATH" MUJOCO_GL=egl
env -u PYTHONPATH dora run dataflow.fake.yaml    # 离线：模拟主臂 -> FakeCArm 从臂 + MuJoCo
env -u PYTHONPATH dora run dataflow.sim.yaml     # 主臂 101 -> MuJoCo
env -u PYTHONPATH dora run dataflow.real.yaml    # 主臂 101 -> 从臂 104 + MuJoCo 同时跟随
python compare_homomorphic.py validation_output/homomorphic_real.jsonl   # 跟随延迟与姿态误差
```

数据流里的设置（与 lerobot-a3 主从遥操一致）：
- 主臂 `--control-mode teach`：连接后切到拖动模式，人手直接拖动；断开时恢复原模式。启动瞬间请扶住把手。
- 从臂 `--safe-limits controller --control-mode mit --approach-once --max-joint-speed 3.0`：
  - 跟随范围与主臂自身限位一致（控制器限位内缩 0.05 rad），**拖动的人要看着从臂，避开台面、纸箱和相邻臂**；
  - MIT 模式，断开时恢复原模式；
  - 只在启动对齐时慢速逼近一次。
- 仿真从臂经 `safety_clip --limits controller` 按同一范围跟随；`compare_homomorphic.py` 以"主臂裁剪到同一范围"为参考统计误差。
- 在 A3T 桌面上实时看仿真：启动 `dora run` 的终端设置 `DISPLAY`（远程登录时同时设置 `XAUTHORITY`），`sim_viewer` 节点会打开 MuJoCo 窗口。没有桌面时只打印提示，不影响运行。

2026-11-27 实测（详见 `docs/validation.md`）：
- POSITION 模式：跟随滞后 220 ms，静止误差 0.0004 rad；
- MIT 模式：滞后 90 ms，运动中误差中位数约 2°，受重力的关节静态下沉最多约 3.4°。

VR 遥操暂缓，见 [`examples/03_workflows/vr_teleoperation/README.md`](examples/03_workflows/vr_teleoperation/README.md)。

## 11. VR 参数来源和标定方法

- **MDH**：由厂商 URDF 推导（`scripts/urdf_to_mdh.py`）。
  - 与 URDF 正运动学误差 2.4e-12 m；
  - URDF 与控制器正运动学在 4 台控制器各 21 组姿态下误差 ≤ 0.011 mm。
  - 参数表与方法见 [`docs/mdh.md`](docs/mdh.md)。
- **rotation、scale、t_ee**：VR 接入后现场标定，模板见 `config/vr.example.yaml`。卷尺测得的指尖位置只用于安全核算，不作为 t_ee。

## 12. 安全注意事项与急停

- **硬件急停**：按钮随电源选配，常闭，必须接好才能上电。A3-T 关节没有抱闸：
  - 未配 UPS 时，按急停或断电，臂会下坠；
  - 配了 UPS 时，臂会自动收回。

  急停后用 `set_ready` 恢复。现场测试时必须有人守急停，动作前清空臂周围，夹爪空载。
- **软件停止**：测试脚本出错时调用 `stop_task(at_once=True)`，立即停止当前任务，伺服保持使能。驱动断开时不下使能，臂停在原位。
- **不下使能**：不要调用 disable、`stop(2)`、`stop(3)`，否则臂会失去保持力而下坠。
- **持久设置**：控制模式、速度、广播周期、拖动参数等会保存在控制器里，其他项目依赖它们。
  - 驱动默认 `control_mode: keep`，不改这些设置；
  - 从臂设为 `position` / `mit`、主臂设为 `teach`（拖动模式）时，连接时切换并确认，断开时恢复原模式；
  - 不要调用 `set_drag_params`（写入后无法读回）。
- **限速**：
  - 驱动对目标限速：首次命令或目标大跳变时以 0.3 rad/s 逼近，之后最高 2 rad/s（`--max-joint-speed` 可调，最大 3）；
  - `--approach-once` 时只在启动对齐时逼近一次（同构遥操用）；
  - 含 NaN/Inf 的命令整条拒收。
- **需要人配合的步骤**（如拖动主臂）：先说明要做什么，现场明确回复"开始"后再启动。
- **现场安全范围**（`config/robot.yaml` 的 `safe_limits`）：
  - 默认 `site`：关节命令裁剪到 (控制器限位 − 0.05 rad) ∩ `constants.SAFE_LIMITS_DEG`；
  - 可按关节改写（deg），没写的关节沿用 site；`controller` 表示只用控制器限位，换了安装环境、尚未重新确认安全范围时不要用；
  - 臂启动时若已在范围外（例如 103 停放时 J2 ≈ 103°），驱动不会主动把它拉回边界：该关节只接受朝范围内的命令，回到范围内后恢复正常裁剪；
  - 安全范围按 A3T 桌面安装环境确认，换位置或周边环境后要重新确认；
  - 同构遥操的数据流用 `controller`：跟随范围与主臂自身限位一致，由拖动的人看着从臂避免碰撞。
- **大范围运动**：真机大范围测试只在安全范围内进行，并用 URDF 正运动学预检指尖高度（`joint_range_sweep.py`）。

## 13. 已知限制

1. VR 遥操暂缓（第 13 项阻塞），rotation、scale、t_ee 未标定。
2. 厂商模型、图纸、手册不随仓库公开：`.gitignore` 排除 `vendor/`、`assets/urdf/`、`assets/meshes/`、`assets/glb/*.glb`，获取链接见 `assets/README.md`。厂商 SDK pycarm 从 GitHub 安装（见第 5 节）。
3. 现场从臂的手指外形改过，仿真用厂商标准手指模型。仿真夹爪行程为 0.074 m，控制器为 0.077 m。
4. 双臂场景脚本 `scripts/build_dual_scene.py` 的布局未标定，验收只用单臂仿真。
5. 仿真碰撞只覆盖台面（底座安装面）和臂自身，碰撞几何用网格凸包，结果偏保守。分拣纸箱、相邻臂、腕部相机都不在模型里，这些仍靠现场安全范围保证。现场爪板的外形与模型里的标准手指不同，但指尖到法兰的距离接近：标准手指 0.165 m，卷尺推算 0.152–0.159 m。
6. 现场安全范围（程序自动下发动作用）是逐个关节确认的，范围较窄（例如 J2 只有 20°），适合验收测试；以后用于自主运行（如接入模型），需要现场重新确认后再放宽。同构遥操按控制器限位跟随，由拖动的人负责避碰。
7. 从臂两种控制模式的取舍（2026-11-27 实测）：
   - POSITION：静止误差 0.0004 rad，跟随滞后约 220 ms；
   - MIT：滞后约 90 ms，但受重力的关节会下沉，大臂后仰时约 3.4°。
   驱动默认不改模式；同构遥操用 `--control-mode mit`，断开时恢复原模式。
8. 驱动只接受 position 命令，速度、力矩、MIT 参数未映射。
9. `dora run` 结束时需要 Ctrl-C：`mujoco_sim` 和 robot 节点不会自行退出。

## 目录结构与管理规则

```text
├── README.md  pyproject.toml  uv.lock  LICENSE  THIRD_PARTY_NOTICES.md  CHANGELOG.md
├── assets/{urdf,meshes,mjcf,glb}/   厂商源文件副本与生成文件，见 assets/README.md
├── config/                          robot.example.yaml、vr.example.yaml、cameras.example.yaml、calibration/
├── docs/                            validation.md（逐项证据）、joint_table.md、mdh.md
├── examples/
│   ├── 01_sdk_tests/                厂商 SDK 最小测试
│   ├── 02_dora_tests/               Dora 节点测试
│   └── 03_workflows/{sim_basic_motion,real_basic_motion,homomorphic_control,vr_teleoperation}/
├── scripts/                         资产生成、MDH 推导、稳定性检查、相机录像
├── src/robots_cvte_a3t/             Forge robot driver 包
├── tests/                           不接硬件的单元测试
├── recordings/                      测试录像，不入库，只保留 README
└── vendor/                          厂商原始文件，不入库，见 vendor/README.md
```

规则：
1. 厂商原件只放 `vendor/`，不改内容、不改文件名，并记录在 `vendor/SHA256SUMS`。
2. `assets/` 中的源文件必须与原件逐字节一致；生成文件在对应 README 写明命令和检查结果。
3. 不提交设备序列号、现场录像、本机绝对路径和个人信息。现场配置放在被忽略的 `config/robot.yaml`、`config/cameras.yaml`。

本仓交付到 PhyAgentOS 工作区时，整体部署为 `robots/cvte_a3t/`。
# adapter-robot-CVTE-A3T

[English](README.md) | [简体中文](README_zh.md)

## Node interfaces and wiring

Repository for the CVTE A3T robot adapter. The implementation and its fake-device example are under review.

The current `main` tree contains documentation only. A runnable entry point, Dora ports, version manifest, Endpoint descriptor and Tool bindings have yet to land on this branch.

The proposed fake-device graph starts `robot-cvte-a3t run --fake --role follower`. Its timer feeds `tick`, the action source feeds `action`, and the robot publishes `state` to a state printer and the action source. [Implementation PR](https://github.com/PhyAgentOS/adapter-robot-CVTE-A3T/pull/1) · [Proposed dataflow](https://github.com/PhyAgentOS/adapter-robot-CVTE-A3T/blob/de25b5c80ac25aa384cd8262a270349ccea7f154/examples/02_dora_tests/dataflow.yaml)
