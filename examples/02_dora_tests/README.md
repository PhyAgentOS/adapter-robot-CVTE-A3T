# 02_dora_tests

Forge robot 节点（`robot-cvte-a3t run`）在 Dora 中的单节点测试（验收第 10 项）。

| 文件 | 内容 |
|---|---|
| `dataflow.yaml` | 不接硬件：robot 节点使用 FakeCArm，配动作源和状态打印 |
| `dataflow.real.yaml` | 真机：从臂 104，HOME 附近 ±0.05 rad，10 s |
| `state_print.py` | 每秒打印一次 JointState 并统计频率 |

robot 节点接口（forge_robot.run_dora_robot_node）：
- 输入 `tick` → 输出 `state`（JointState：joint1–6 rad，gripper 两指总开口 m）；
- 输入 `action` / `action/<source>`（sparse JointCommand）或 `master_state`（主臂 JointState）→ 从臂命令；
- 主臂用 `--role master` 运行，只读。

运行：`PATH="$PWD/../../.venv/bin:$PATH" env -u PYTHONPATH dora run dataflow.yaml`
