# assets

| 目录 | 内容 | 类别 | 来源 / 生成命令 |
|---|---|---|---|
| `urdf/` | `carm_a3t.urdf`；`carm_a3t.csv`（SolidWorks 导出的连杆与关节参数表） | 厂商源文件（原件副本） | 厂商 ROS 2 包 `carm_a3t` 的 `urdf/` |
| `meshes/` | URDF 引用的 10 个 STL：`base_link`、`link1`–`link6`、`gripper_base`、`gripper_left`、`gripper_right` | 厂商源文件（原件副本） | 同一个包的 `meshes/` |
| `mjcf/` | `cvte_a3t.xml`（机器人）、`scene.xml`（场景：地面、灯光、观察相机） | 生成文件 | `python scripts/urdf_to_mjcf.py` |
| `glb/` | `cvte_a3t.glb`（零位，带连杆层级） | 生成文件 | `python scripts/mjcf_to_glb.py`，见 `glb/README.md` |

## 厂商源文件

- 提供方：CVTE。路径为 CArm 用户文档中心（飞书）→ A3-T 机械臂 → 机械臂模型。
- 原始包：ROS 2 包 `carm_a3t`，SolidWorks 导出；`package.xml` 中版本为 `0.0.0`，许可证一栏为 "TODO"。
- 时间：2026-11-26 获取；包内 URDF 的文件时间为 2026-09-03。
- 校验：在本目录执行 `sha256sum -c SHA256SUMS`。
- URDF 里的网格路径写作 `package://carm_a3t/meshes/*.STL`，对应本目录的 `meshes/`。
- 原始包还有未被 URDF 引用的 `gripper.STL`、`payload.STL`，没有拷入。
- 原始包的 `bind/joints_bind.json` 写明了 URDF 关节和 SDK 状态的对应关系：
  - `joint1`–`joint6` 对应 `joints[0]`–`joints[5]`；
  - 两个手指关节都对应 `efPos[0]`。

## 生成文件

**MJCF**：`python scripts/urdf_to_mjcf.py`。

用 MuJoCo 自带的 URDF 解析器编译厂商 URDF，再做以下后处理：
- 各 body 打开重力补偿（gravcomp），对应控制器的重力补偿；
- 臂体参与碰撞：对地面（= 底座安装面）和不相邻连杆之间都会产生接触。只排除两类正常接触：base_link 与 link1（网格凸包在安装面处重叠），以及两个手指之间（夹爪闭合时本来就会接触）。自检要求 HOME 和现场安全范围 sweep 的每个航点都没有接触；
- 两指加等量约束，并加 `gripper_opening` tendon，它的长度就是两指总开口；
- 6 个关节和夹爪各一个 position 执行器，力限约为额定力矩的 2 倍；URDF 中 `effort=100` 是导出工具的占位值，不采用；
- 加 `flange`、`gripper_center` 两个 site，以及 `home` keyframe。

自检（脚本自带）：
- 关节名、顺序、轴、限位与 URDF 一致；
- 300 组随机姿态下，MJCF 与 URDF 正运动学误差：位置 4.4e-7 m，姿态 1.6e-6 rad（MJCF 四元数保留 6 位有效数字）。

**GLB**：见 `glb/README.md`。

## 获取厂商文件（不随仓库公开）

按项目决定，厂商的模型、图纸、手册不随仓库公开，仓库里只保留获取链接。`.gitignore` 排除：
- `urdf/`、`meshes/`；
- 由网格导出的 `glb/*.glb`；
- 厂商原始资料目录 `vendor/`。

| 内容 | 链接 | 说明 |
|---|---|---|
| A3-T 模型（ROS 2 包 `carm_a3t`：URDF、STL）、产品手册、STEP 图纸 | [CArm 用户文档中心](https://cvte-bot.feishu.cn/wiki/GyGbwKeWMiqEfDk80QXc9zeCnjf) | 飞书，需要登录；路径：A3-T 机械臂 → 机械臂模型 |
| 厂商 SDK pycarm（包名 `carm`） | <https://github.com/cvte-robotics/pycarm> | 本仓使用提交 `126fbbe`（0.1.20260731） |
| SDK 使用示例 | <https://github.com/cvte-robotics/carm_demo> | |
| 抓取示例（眼在手上） | <https://github.com/cvte-robotics/carm_grasp> | |
| 厂商其他示例 | <https://github.com/cvte-robotics> | |
| 产品官网 | <https://www.cvte.com/product/flexiblemanipulator> | |

克隆仓库后：
1. 从文档中心下载 `carm_a3t` 包，把 `urdf/carm_a3t.urdf`、`urdf/carm_a3t.csv` 放进 `assets/urdf/`，把 URDF 引用的 10 个 STL 放进 `assets/meshes/`；
2. 在 `assets/` 执行 `sha256sum -c SHA256SUMS`，确认与本仓验证时用的版本逐字节一致；
3. 执行 `python scripts/urdf_to_mjcf.py --check` 自检（或去掉 `--check` 重新生成），需要 GLB 时再执行 `python scripts/mjcf_to_glb.py`。

`mjcf/` 只含参数和网格引用，不含网格数据，入库；加载时需要 `meshes/`。

## 已知差异

- J4 限位：URDF 和控制器都是 ±90°，产品手册写 ±153°，以控制器为准。
- 夹爪行程：URDF 单指 0–0.037 m（总开口 0.074 m）；控制器末端配置 0–0.077 m；现场从臂实测最大开口约 0.066 m。
- 仿真用厂商标准手指模型，现场从臂的手指外形已改（不影响末端电机）。
