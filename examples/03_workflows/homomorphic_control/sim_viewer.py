#!/usr/bin/env python3
"""在桌面窗口里实时显示仿真从臂（MuJoCo 被动查看器），供同构控制时现场观察。

- 输入 state：mujoco 节点的 proprio_state（6 个关节 rad + 夹爪总开口 m）；
- 只按收到的状态摆出姿态（运动学），不做物理计算，物理仿真仍在 mujoco 节点里；
- 窗口里可以用鼠标旋转、缩放视角；
- 需要图形桌面：运行 dora 的终端要有 DISPLAY（远程登录时一并设置 XAUTHORITY）。
  没有桌面或打不开窗口时只打印一条提示，继续接收数据，不影响其他节点；关掉窗口同样不影响。
"""

from __future__ import annotations

import os

os.environ["MUJOCO_GL"] = "glfw"  # 查看器用 GLFW；其他节点的离屏渲染设置不受影响

import logging  # noqa: E402
import signal  # noqa: E402
import sys  # noqa: E402
from pathlib import Path  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src"))

import mujoco  # noqa: E402
from dora import Node  # noqa: E402
from forge_msgs import JointState  # noqa: E402

from robots_cvte_a3t.constants import ARM_JOINTS, FINGER_JOINTS, GRIPPER_JOINT  # noqa: E402

logger = logging.getLogger("sim_viewer")
SCENE = ROOT / "assets" / "mjcf" / "scene.xml"


def open_viewer(model: mujoco.MjModel, data: mujoco.MjData):
    if not os.environ.get("DISPLAY"):
        logger.warning("没有 DISPLAY，不显示仿真窗口（数据流照常运行）")
        return None
    try:
        import mujoco.viewer

        viewer = mujoco.viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False)
    except Exception as exc:  # noqa: BLE001
        logger.warning("打不开仿真窗口：%s（数据流照常运行）", exc)
        return None
    with viewer.lock():
        viewer.cam.lookat[:] = (0.1, 0.0, 0.35)
        viewer.cam.distance = 1.5
        viewer.cam.azimuth = 140.0
        viewer.cam.elevation = -20.0
    viewer.sync()
    logger.info("仿真窗口已打开（DISPLAY=%s）", os.environ["DISPLAY"])
    return viewer


def main() -> int:
    # 由 dora 的 STOP 事件结束；Ctrl-C 直接打断 GLFW 绘制线程会导致段错误
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    address = {name: int(model.jnt_qposadr[model.joint(name).id]) for name in (*ARM_JOINTS, *FINGER_JOINTS)}
    viewer = open_viewer(model, data)

    node = Node()
    for event in node:
        if event["type"] in ("STOP", "ERROR"):
            break
        if event["type"] != "INPUT" or event["id"] != "state":
            continue
        if viewer is None or not viewer.is_running():
            continue
        state = JointState.from_arrow(event["value"])
        positions = dict(zip(state.name, state.position))
        with viewer.lock():
            for name in ARM_JOINTS:
                if name in positions:
                    data.qpos[address[name]] = float(positions[name])
            if GRIPPER_JOINT in positions:
                for finger in FINGER_JOINTS:
                    data.qpos[address[finger]] = float(positions[GRIPPER_JOINT]) / 2.0
            mujoco.mj_forward(model, data)
        viewer.sync()
    if viewer is not None:
        viewer.close()
    logger.info("仿真窗口已关闭")
    logging.shutdown()
    return 0


if __name__ == "__main__":
    code = main()
    sys.stdout.flush()
    os._exit(code)  # 跳过解释器清理阶段：GLFW 线程在清理时可能段错误
