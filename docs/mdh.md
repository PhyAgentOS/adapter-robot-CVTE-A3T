# MDH 参数（验收第 14 项）

## 1. 参数

约定（Craig Modified DH）：`^{i-1}T_i = Rx(alpha_{i-1}) · Tx(a_{i-1}) · Rz(theta0_i + q_i) · Tz(d_i)`。
关节角 q_i 以加号叠到 theta0_i 上，正方向与 URDF、控制器一致。

| i | 关节 | alpha_{i-1}（rad） | a_{i-1}（m） | theta0_i（rad） | d_i（m） |
|---|---|---|---|---|---|
| 1 | joint1 | 0 | 0 | 0 | 0.157 |
| 2 | joint2 | −1.570800 | 0 | 3.141593 | 0 |
| 3 | joint3 | 0 | 0.350000 | 2.824800 | 0 |
| 4 | joint4 | 0 | 0.253620 | 0.316764 | 0 |
| 5 | joint5 | −1.570796 | 0.078500 | 1.570796 | 0 |
| 6 | joint6 | 1.570796 | 0 | −1.570800 | 0 |

固定变换：
- 底座坐标系 → frame 0：单位变换。7e-6 的残差来自 URDF 中 1.5708 的舍入。
- frame 6 → 法兰（`gripper_base` 坐标系，即控制器 tool0）：沿 z 平移 0.0465 m，无旋转。

参数也写在 `config/vr.example.yaml` 的 `mdh` 字段中。

## 2. 来源与推导方法

- 来源：厂商 URDF `assets/urdf/carm_a3t.urdf`（ROS 2 包 `carm_a3t`，与现场在用副本逐字节一致）。
- 推导：`python scripts/urdf_to_mdh.py`，实现见 `src/robots_cvte_a3t/mdh.py`。
  1. 在 q = 0 时求各关节轴在底座系中的方向和位置；
  2. 相邻轴取公垂线作为 x 轴：
     - J2、J3、J4 三轴平行，公垂线不唯一，取过上一条公垂线落点的那条，使 d = 0；
     - 相交轴的 x 正负取与上一坐标系 x 同向；
  3. 由相邻坐标系的相对变换分解出 alpha、a、theta0、d，并检查每一节都符合 MDH 形式。

## 3. 验证

| 验证 | 方法 | 结果 |
|---|---|---|
| MDH 与 URDF | `python scripts/urdf_to_mdh.py --check 2000`：限位内随机 2000 组关节角，比较法兰位姿 | 位置最大误差 2.4e-12 m，姿态最大误差 4.7e-8 rad |
| URDF 与控制器 | `examples/01_sdk_tests/read_state.py`：4 台控制器各 21 组关节角，用控制器正运动学（`getKinematics`，tool0）对比 URDF 法兰位姿；只计算，不运动 | 位置最大误差 0.011 mm，姿态最大误差 0.0013° |
| 单元测试 | `tests/test_mdh.py` | 通过 |

结论：MDH 参数与控制器内部运动学模型一致，误差在 0.011 mm 以内。

## 4. 其余 VR 参数

rotation（手柄到底座）、scale（位移缩放）、t_ee（工具点外参）属于 VR 遥操参数。VR 本轮暂缓，这三项待接入后现场标定，见 `config/vr.example.yaml`。

卷尺测得的指尖位置（法兰外 0.152–0.159 m）只用于安全核算，不作为 t_ee 的标定结果。
