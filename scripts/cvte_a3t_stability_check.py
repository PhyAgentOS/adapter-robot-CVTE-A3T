#!/usr/bin/env python3
"""仿真稳定性检查，验收 SKILL 指定的入口。

流程：
1. 从 HOME 出发，6 个关节各以不同频率做正弦摆动（幅值 --amplitude rad，目标裁剪到现场安全范围
   constants.SAFE_LIMITS_DEG，与真机一致），夹爪同时往复开合，共仿真 --seconds 秒；
2. 回到 HOME 保持 2 s。

检查项：
- qpos/qvel/qacc 全程没有 NaN 或 Inf；
- MuJoCo 没有 BADQACC 等数值告警；
- 全程没有接触（臂对地面、不相邻连杆之间）；
- 动态跟踪误差没有失控；
- 回到 HOME 后的稳态误差足够小。

结果以 JSON 打印；任一检查失败时退出码为 1。

用法（仓库根目录）：
    python scripts/cvte_a3t_stability_check.py --seconds 30 --amplitude 0.2
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from robots_cvte_a3t.constants import ARM_JOINTS, GRIPPER_LIMITS, HOME, SAFE_LIMITS  # noqa: E402
from robots_cvte_a3t.sim_check import contacts, summarize  # noqa: E402

DEFAULT_XML = ROOT / "assets" / "mjcf" / "scene.xml"
FREQS_HZ = (0.20, 0.25, 0.30, 0.35, 0.40, 0.45)
MAX_DYNAMIC_ERROR = 0.1  # rad，跟踪误差超过即判定失控
MAX_HOLD_ERROR = 0.005  # rad，回 HOME 后的稳态误差


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--xml", type=Path, default=DEFAULT_XML)
    parser.add_argument("--seconds", type=float, default=30.0)
    parser.add_argument("--amplitude", type=float, default=0.2, help="关节正弦幅值 rad")
    args = parser.parse_args(argv)

    model = mujoco.MjModel.from_xml_path(str(args.xml))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)

    n = len(ARM_JOINTS)
    home = np.array(HOME)
    lower = np.array([SAFE_LIMITS[j][0] for j in ARM_JOINTS])
    upper = np.array([SAFE_LIMITS[j][1] for j in ARM_JOINTS])
    omega = 2 * math.pi * np.array(FREQS_HZ)
    g_mid = 0.5 * (GRIPPER_LIMITS[0] + GRIPPER_LIMITS[1])
    g_amp = 0.4 * (GRIPPER_LIMITS[1] - GRIPPER_LIMITS[0])

    nonfinite_steps = 0
    max_dynamic_error = 0.0
    steps = 0
    found: list = []
    wall_start = time.perf_counter()
    while data.time < args.seconds:
        t = data.time
        data.ctrl[:n] = np.clip(home + args.amplitude * np.sin(omega * t), lower, upper)
        data.ctrl[n] = g_mid + g_amp * math.sin(2 * math.pi * 0.3 * t)
        mujoco.mj_step(model, data)
        steps += 1
        if data.ncon:
            found += contacts(model, data)
        if not (np.all(np.isfinite(data.qpos)) and np.all(np.isfinite(data.qvel)) and np.all(np.isfinite(data.qacc))):
            nonfinite_steps += 1
            break
        if t > 1.0:
            max_dynamic_error = max(max_dynamic_error, float(np.max(np.abs(data.ctrl[:n] - data.qpos[:n]))))

    data.ctrl[:n] = home
    data.ctrl[n] = 0.0
    hold_end = data.time + 2.0
    while data.time < hold_end and nonfinite_steps == 0:
        mujoco.mj_step(model, data)
        if data.ncon:
            found += contacts(model, data)
    hold_error = float(np.max(np.abs(data.qpos[:n] - home)))
    wall = time.perf_counter() - wall_start

    warnings = {
        mujoco.mjtWarning(i).name: int(data.warning[i].number)
        for i in range(len(data.warning))
        if data.warning[i].number > 0
    }
    report = {
        "model": str(args.xml.relative_to(ROOT) if args.xml.is_relative_to(ROOT) else args.xml),
        "seconds": args.seconds,
        "amplitude_rad": args.amplitude,
        "joint_range": "现场安全范围（constants.SAFE_LIMITS_DEG）",
        "timestep": model.opt.timestep,
        "steps": steps,
        "realtime_factor": round((args.seconds + 2.0) / wall, 1) if wall > 0 else None,
        "nonfinite": nonfinite_steps > 0,
        "mujoco_warnings": warnings,
        "contacts": summarize(found),
        "max_dynamic_tracking_error_rad": round(max_dynamic_error, 5),
        "hold_error_rad": round(hold_error, 6),
    }
    ok = (
        nonfinite_steps == 0
        and not warnings
        and not found
        and max_dynamic_error < MAX_DYNAMIC_ERROR
        and hold_error < MAX_HOLD_ERROR
    )
    report["result"] = "pass" if ok else "fail"
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
