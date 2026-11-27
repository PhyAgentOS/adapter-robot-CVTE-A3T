# 01_sdk_tests

直接调用厂商 SDK（pycarm，包名 `carm`），不经过 Forge。会动臂的脚本默认只打印计划，加 `--execute` 才执行。

| 脚本 | 内容 | 验收项 | 是否动臂 |
|---|---|---|---|
| `read_state.py` | 读版本、状态、限位、末端配置，采样推送频率，控制器与 URDF 正运动学对比 | 3、14 | 否 |
| `move_single_joint.py` | 逐关节 +0.05 rad 再回原位（PVT 3 s） | 4 | 是 |
| `gripper_open_close.py` | 夹爪 张开 → 闭合 → 半开 × 3 | 5 | 只动夹爪 |
| `joint_range_sweep.py` | 安全范围内逐关节 最小 → 最大 → 归零，URDF 预检指尖高度 | 8 | 是 |
| `move_home.py` | 低速回 HOME（≤ 10 deg/s，PVT），URDF 预检指尖高度；Dora 真机测试前用，保证从统一起点开始 | 10、11 前置 | 是 |
| `_sdk_common.py` | 连接、运动前检查（POSITION、伺服使能、无报错）、限位读取 | — | — |

安全约定：不切换控制模式、不改速度等持久设置；出错时 `stop_task(at_once=True)`，不下使能。
结构化结果在 `validation_output/`，原始日志在 `out/`（不入库）。
