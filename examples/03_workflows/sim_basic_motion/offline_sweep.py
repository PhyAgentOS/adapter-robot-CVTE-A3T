#!/usr/bin/env python3
"""离线 MuJoCo 验证（验收第 6–7 项），不依赖 Dora。

第 6 项：
- 模型可加载，碰撞已启用；
- joint 数量、名称、顺序、轴、限位与 URDF 一致；
- 从 HOME 出发，每个关节 +0.05 rad、夹爪 +0.02 m，状态都朝正向变化。

第 7 项：用与真机第 8 项相同的计划逻辑（robots_cvte_a3t.sweep）：
- 回到 HOME；每个关节依次走 最小 -> 最大 -> 归零，其余关节保持 HOME；
  0° 不在范围内的关节，"归零"回到 HOME 参考位；
- 夹爪走 0 -> 最大 -> 0。
范围用 --limits 选择：
- work（默认）：constants.SIM_SWEEP_LIMITS_DEG，按 lerobot-a3 的关节行程和工作面高度推导，
  夹爪能下到台面附近（scripts/derive_sim_sweep_range.py）；
- safe：现场安全范围 constants.SAFE_LIMITS_DEG，与真机第 8 项完全相同。

判定：每段都要到位（6 个关节最大误差 ≤ 0.02 rad，夹爪 ≤ 2 mm），并且整段仿真过程中
没有任何接触（臂对地面、不相邻连杆之间；模型已排除底座与 link1 的凸包伪接触和两指互碰）。

执行器是 position 类型（见 assets/mjcf/cvte_a3t.xml）。sweep 各段与 Dora sweep 一样按三次平滑曲线插值 ctrl 目标
（平均 ≤ --speed deg/s、每段 ≥ 3 s），再等稳定；方向检查直接写目标。每个航点写一行 JSONL。

用法（在本目录执行）：
    python offline_sweep.py
    python offline_sweep.py --output validation_output/sim_sweep.jsonl
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src"))

from robots_cvte_a3t.constants import (  # noqa: E402
    ARM_JOINTS,
    FINGER_JOINTS,
    FINGER_STROKE,
    GRIPPER_LIMITS,
    HOME,
    JOINT_LIMITS,
    SAFE_LIMITS,
    SIM_SWEEP_LIMITS,
)
from robots_cvte_a3t.sim_check import contacts, summarize  # noqa: E402
from robots_cvte_a3t.sweep import range_sweep_plan, segment_duration, smoothstep  # noqa: E402

DEFAULT_XML = ROOT / "assets" / "mjcf" / "scene.xml"
GRIPPER_INSET = 0.002  # m，夹爪最大开口内缩量
ARM_TOL = 0.02  # rad，到位阈值
GRIPPER_TOL = 0.002  # m，夹爪到位阈值
DIRECTION_STEP = 0.05  # rad，与真机第 4 项相同
N_ARM = len(ARM_JOINTS)
LIMITS = {"work": SIM_SWEEP_LIMITS, "safe": SAFE_LIMITS}


def check_model(model: mujoco.MjModel) -> list[str]:
    """第 6 项静态检查，返回错误列表。"""
    errors: list[str] = []
    if model.nq != N_ARM + 2 or model.nu != N_ARM + 1:
        errors.append(f"nq/nu={model.nq}/{model.nu}，期望 {N_ARM + 2}/{N_ARM + 1}")
    expected = list(ARM_JOINTS) + list(FINGER_JOINTS)
    for index, name in enumerate(expected):
        if index >= model.njnt:
            errors.append(f"缺少 {name}")
            continue
        joint = model.joint(index)
        if joint.name != name:
            errors.append(f"joint[{index}]={joint.name}，期望 {name}")
        if not np.allclose(model.jnt_axis[index], (0, 0, 1)):
            errors.append(f"{name} axis={model.jnt_axis[index]}，期望 (0,0,1)（URDF）")
        limits = JOINT_LIMITS.get(name, (0.0, FINGER_STROKE))
        if not np.allclose(model.jnt_range[index], limits, atol=1e-6):
            errors.append(f"{name} range={model.jnt_range[index]}，期望 {limits}")
    for index, name in enumerate(ARM_JOINTS):
        target = int(model.actuator_trnid[index, 0])
        if model.actuator(index).name != name or model.joint(target).name != name:
            errors.append(f"actuator[{index}] 不是驱动 {name}")
    if model.nu > N_ARM:
        gripper = model.actuator(N_ARM)
        if gripper.name != "gripper" or model.actuator_trntype[N_ARM] != mujoco.mjtTrn.mjTRN_TENDON:
            errors.append("actuator[6] 应为驱动 gripper_opening tendon 的 gripper")
    no_collision = [g for g in range(model.ngeom) if model.geom_bodyid[g] != 0 and model.geom_contype[g] == 0]
    if no_collision:
        errors.append(f"{len(no_collision)} 个臂体几何体未启用碰撞，请用 scripts/urdf_to_mjcf.py 重新生成模型")
    return errors


def measured(data: mujoco.MjData) -> np.ndarray:
    """6 个关节角 + 夹爪总开口。"""
    return np.concatenate([data.qpos[:N_ARM], [data.qpos[N_ARM] + data.qpos[N_ARM + 1]]])


def move(model: mujoco.MjModel, data: mujoco.MjData, start: np.ndarray, goal: np.ndarray, duration: float) -> list:
    """把 ctrl 目标从 start 按三次平滑曲线插值到 goal（与 Dora sweep 相同），返回过程中出现的接触。"""
    found: list = []
    t0 = data.time
    while data.time - t0 < duration:
        s = smoothstep((data.time - t0) / duration)
        data.ctrl[:] = start + (goal - start) * s
        mujoco.mj_step(model, data)
        if data.ncon:
            found += contacts(model, data)
    return found


def servo(model: mujoco.MjModel, data: mujoco.MjData, target: np.ndarray, max_time: float) -> tuple[bool, float, list]:
    """写入 ctrl 并步进，直到连续 0.2 s 稳定在目标附近。返回 (是否稳定, 用时, 过程中出现的接触)。"""
    data.ctrl[:] = target
    tolerance = np.array([0.005] * N_ARM + [0.0005])
    needed = int(0.2 / model.opt.timestep)
    settled = 0
    start = data.time
    found: list = []
    while data.time - start < max_time:
        mujoco.mj_step(model, data)
        if data.ncon:
            found += contacts(model, data)
        if not (np.all(np.isfinite(data.qpos)) and np.all(np.isfinite(data.qvel))):
            return False, data.time - start, found
        near = np.all(np.abs(measured(data) - target) < tolerance)
        slow = np.max(np.abs(data.qvel)) < 0.05
        settled = settled + 1 if near and slow else 0
        if settled >= needed:
            return True, data.time - start, found
    return False, max_time, found


def reset_home(model: mujoco.MjModel, data: mujoco.MjData) -> np.ndarray:
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    return np.array(list(HOME) + [0.0])


def degrees(values) -> list[float]:
    return [round(math.degrees(float(v)), 3) for v in values]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--xml", type=Path, default=DEFAULT_XML)
    parser.add_argument("--output", type=Path, default=Path("validation_output/sim_sweep.jsonl"))
    parser.add_argument("--max-time", type=float, default=8.0, help="单航点最长仿真秒数")
    parser.add_argument("--limits", choices=tuple(LIMITS), default="work", help="sweep 范围，见文件头说明")
    parser.add_argument("--speed", type=float, default=20.0, help="sweep 平均角速度上限 deg/s")
    args = parser.parse_args(argv)

    model = mujoco.MjModel.from_xml_path(str(args.xml))
    data = mujoco.MjData(model)
    errors = check_model(model)
    for message in errors:
        print(f"FAIL: {message}", file=sys.stderr)
    if errors:
        return 1
    print(f"模型加载 OK：nq={model.nq} nu={model.nu}，joint 名称/顺序/轴/限位与 URDF 一致，碰撞已启用")

    args.output.parent.mkdir(parents=True, exist_ok=True)
    results: list[bool] = []
    with args.output.open("w", encoding="utf-8") as handle:

        def emit(record: dict) -> None:
            handle.write(json.dumps(record, ensure_ascii=False) + "\n")
            results.append(record["pass"])
            status = "OK" if record["pass"] else "FAIL"
            note = f" 接触 {record['contacts']}" if record["contacts"] else ""
            print(f"{record['check']:9s} {record['joint']:8s} {record.get('waypoint', ''):5s} {record['summary']} {status}{note}")

        # 第 6 项：方向检查，从 HOME 出发给正向增量
        for index, name in enumerate(list(ARM_JOINTS) + ["gripper"]):
            base = reset_home(model, data)
            if name == "gripper":
                base[N_ARM] = 0.02
                servo(model, data, base, args.max_time)
            start = measured(data)[index]
            target = base.copy()
            target[index] += 0.02 if name == "gripper" else DIRECTION_STEP
            ok, _, found = servo(model, data, target, args.max_time)
            actual = float(measured(data)[index])
            emit(
                {
                    "check": "direction",
                    "joint": name,
                    "start": round(float(start), 6),
                    "target": round(float(target[index]), 6),
                    "actual": round(actual, 6),
                    "contacts": summarize(found),
                    "pass": bool(ok and actual > start and not found),
                    "summary": f"{start:+.4f} -> {actual:+.4f}（目标 {target[index]:+.4f}）",
                }
            )

        # 第 7 项：HOME + 每个关节 最小 -> 最大 -> 归零
        print(f"sweep 范围：{args.limits}")
        target = reset_home(model, data)
        for step in range_sweep_plan(LIMITS[args.limits]):
            start = target.copy()
            target[:N_ARM] = step.target
            found = move(model, data, start, target, segment_duration(start[:N_ARM], target[:N_ARM], speed_deg=args.speed))
            ok, elapsed, settle_found = servo(model, data, target, args.max_time)
            found += settle_found
            actual = data.qpos[:N_ARM].copy()
            error = float(np.max(np.abs(actual - np.array(step.target))))
            emit(
                {
                    "check": "sweep",
                    "joint": step.joint,
                    "waypoint": step.waypoint,
                    "reference": step.reference,
                    "target_deg": degrees(step.target),
                    "actual_deg": degrees(actual),
                    "max_error_rad": round(error, 6),
                    "tolerance": ARM_TOL,
                    "settle_s": round(elapsed, 3),
                    "contacts": summarize(found),
                    "pass": bool(ok and error <= ARM_TOL and not found),
                    "summary": f"最大误差 {error:.4f} rad，{elapsed:.2f} s",
                }
            )
        for waypoint, value in (("min", GRIPPER_LIMITS[0]), ("max", GRIPPER_LIMITS[1] - GRIPPER_INSET), ("zero", 0.0)):
            start = target.copy()
            target[N_ARM] = value
            found = move(model, data, start, target, 2.0)
            ok, elapsed, settle_found = servo(model, data, target, args.max_time)
            found += settle_found
            actual = float(measured(data)[N_ARM])
            emit(
                {
                    "check": "sweep",
                    "joint": "gripper",
                    "waypoint": waypoint,
                    "target": round(value, 6),
                    "actual": round(actual, 6),
                    "tolerance": GRIPPER_TOL,
                    "settle_s": round(elapsed, 3),
                    "contacts": summarize(found),
                    "pass": bool(ok and abs(actual - value) <= GRIPPER_TOL and not found),
                    "summary": f"{value:.4f} -> {actual:.4f} m，{elapsed:.2f} s",
                }
            )

    passed = sum(results)
    print(f"结果：{passed}/{len(results)} 通过（到位且无接触），记录 {args.output}")
    return 0 if passed == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())
