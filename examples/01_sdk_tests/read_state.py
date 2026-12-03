#!/usr/bin/env python3
"""SDK 最小测试：只读读取 A3-T 状态（验收第 3 项），不下发任何控制命令。

对每台控制器依次：
1. 连接；
2. 读版本、状态、关节参数（限位、速度）、末端配置、夹爪、工具坐标和笛卡尔位姿；
3. 连续采样 --seconds 秒，统计状态推送频率，检查数值是否有效（无 NaN/Inf）；
4. 用控制器的正运动学求法兰位姿（只计算，不运动）：
   - 随机取 --fk-samples 组关节角，另加当前关节角；
   - 与 URDF 正运动学对比，作为第 14 项的输入；
5. 断开。

只调用 pycarm 的查询接口：
- 被动读取控制器推送的状态；
- getJointParams、getEeffParams、getCoordinate、getKinematics(forward)。
不调用任何 set、move、track 或 low 接口。

用法：
    python read_state.py --ip 10.42.0.101 --ip 10.42.0.102 --seconds 10
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from robots_cvte_a3t.constants import ARM_JOINTS, JOINT_LIMITS  # noqa: E402
from robots_cvte_a3t.urdf_fk import UrdfModel  # noqa: E402

URDF = ROOT / "assets" / "urdf" / "carm_a3t.urdf"


def _safe(fn, *args, **kwargs):
    try:
        return fn(*args, **kwargs)
    except Exception as exc:  # noqa: BLE001 - 只读探针，记录异常继续
        return {"error": f"{type(exc).__name__}: {exc}"}


def _quat_xyzw_to_matrix(q: list[float]) -> np.ndarray:
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def probe(ip: str, seconds: float, fk_samples: int, urdf: UrdfModel) -> dict:
    from carm import CArmSingleCol

    report: dict = {"ip": ip, "time": datetime.now().isoformat(timespec="seconds")}
    arm = CArmSingleCol(server_ip=ip)
    kernel = arm._impl  # noqa: SLF001 - 计数推送和调用正运动学需要内核对象
    stamps: list[float] = []
    if hasattr(kernel, "on_update"):
        # pycarm 每收到一帧状态推送调用一次，参数是时间戳
        kernel.on_update(lambda *_: stamps.append(time.monotonic()))

    report["connected"] = arm.connect(server_ip=ip, port=8090, timeout=3.0) == 1
    if not report["connected"]:
        return report
    try:
        time.sleep(1.0)  # 等首帧状态和连接时自动查询的限位
        report["version"] = _safe(arm.get_version)
        report["status"] = _safe(arm.get_status)
        report["joint_params"] = _safe(arm.get_config)
        report["eeff_config"] = _safe(arm.get_eeff_config)
        report["eeff"] = {
            "type": _safe(arm.get_eeff_type),
            "dof": _safe(arm.get_eeff_dof),
            "connected": _safe(arm.get_eeff_connect),
            "gripper_state": _safe(arm.get_gripper_state),
            "gripper_pos": _safe(arm.get_gripper_pos),
        }
        tool_index = _safe(arm.get_tool_index)
        report["tool_index"] = tool_index
        report["tool0_coordinate"] = _safe(arm.get_tool_coordinate, 0)
        if isinstance(tool_index, int) and tool_index != 0:
            report["tool_current_coordinate"] = _safe(arm.get_tool_coordinate, tool_index)
        report["cart_pose"] = _safe(arm.get_cart_pose)

        # 采样
        stamps.clear()
        samples = []
        polled = 0
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            q = arm.get_joint_pos()
            samples.append(list(q) if q else [])
            polled += 1
            time.sleep(0.01)
        valid = [s for s in samples if len(s) == len(ARM_JOINTS)]
        array = np.array(valid, dtype=float) if valid else np.zeros((0, len(ARM_JOINTS)))
        intervals = np.diff(stamps) if len(stamps) > 1 else np.array([])
        report["sampling"] = {
            "seconds": seconds,
            "push_messages": len(stamps),
            "push_rate_hz": round(len(stamps) / seconds, 2),
            "push_interval_ms_p50": round(float(np.median(intervals)) * 1000, 2) if intervals.size else None,
            "push_interval_ms_max": round(float(np.max(intervals)) * 1000, 2) if intervals.size else None,
            "polled": polled,
            "valid_polls": len(valid),
            "all_finite": bool(np.all(np.isfinite(array))) if array.size else False,
            "joint_pos_mean_rad": array.mean(axis=0).round(6).tolist() if array.size else [],
            "joint_pos_span_rad": (array.max(axis=0) - array.min(axis=0)).round(6).tolist() if array.size else [],
        }
        report["joint_vel"] = _safe(arm.get_joint_vel)
        report["joint_tau"] = _safe(arm.get_joint_tau)

        # 正运动学对比（控制器只计算，不运动）
        rng = np.random.default_rng(0)
        params = report["joint_params"] if isinstance(report["joint_params"], dict) else {}
        lower = np.array(params.get("limit_lower", [JOINT_LIMITS[j][0] for j in ARM_JOINTS])[: len(ARM_JOINTS)])
        upper = np.array(params.get("limit_upper", [JOINT_LIMITS[j][1] for j in ARM_JOINTS])[: len(ARM_JOINTS)])
        urdf_lower = np.array([JOINT_LIMITS[j][0] for j in ARM_JOINTS])
        urdf_upper = np.array([JOINT_LIMITS[j][1] for j in ARM_JOINTS])
        lo, hi = np.maximum(lower, urdf_lower) + 0.1, np.minimum(upper, urdf_upper) - 0.1
        configs = [rng.uniform(lo, hi).tolist() for _ in range(fk_samples)]
        if array.size:
            configs.append(array[-1].tolist())
        fk_rows = []
        for q in configs:
            pose = _safe(kernel.forward_kine, q, 0)
            poses = urdf.link_poses(dict(zip(ARM_JOINTS, q)))
            flange = poses["gripper_base"]
            row = {"q": [round(v, 6) for v in q], "controller_tool0": pose, "urdf_flange_xyz": flange[:3, 3].round(6).tolist()}
            if isinstance(pose, list) and len(pose) == 7:
                row["pos_err_mm"] = round(float(np.linalg.norm(np.array(pose[:3]) - flange[:3, 3])) * 1000, 3)
                rot = _quat_xyzw_to_matrix(pose[3:]).T @ flange[:3, :3]
                row["rot_err_deg"] = round(math.degrees(math.acos(np.clip((np.trace(rot) - 1) / 2, -1, 1))), 4)
            fk_rows.append(row)
        report["fk_compare"] = fk_rows
    finally:
        arm.disconnect()
    return report


def summarize(report: dict) -> None:
    print(f"\n== {report['ip']}  connected={report.get('connected')}")
    if not report.get("connected"):
        return
    print(f"   version: {report.get('version')}")
    print(f"   status: {json.dumps(report.get('status'), ensure_ascii=False)[:400]}")
    params = report.get("joint_params") or {}
    if isinstance(params, dict) and "limit_lower" in params:
        lo = [round(math.degrees(v), 1) for v in params["limit_lower"]]
        hi = [round(math.degrees(v), 1) for v in params["limit_upper"]]
        print(f"   limits (deg): lower={lo} upper={hi}")
        if "joint_vel" in params:
            print(f"   max vel (deg/s): {[round(math.degrees(v), 1) for v in params['joint_vel']]}")
    print(f"   eeff: {report.get('eeff')}  tool_index={report.get('tool_index')} tool0={report.get('tool0_coordinate')}")
    s = report.get("sampling", {})
    print(
        f"   push: {s.get('push_rate_hz')} Hz ({s.get('push_messages')} msgs/{s.get('seconds')} s, "
        f"p50 {s.get('push_interval_ms_p50')} ms, max {s.get('push_interval_ms_max')} ms); finite={s.get('all_finite')}"
    )
    mean = s.get("joint_pos_mean_rad") or []
    print(f"   joints (deg): {[round(math.degrees(v), 2) for v in mean]}  span(rad)={s.get('joint_pos_span_rad')}")
    errs = [r for r in report.get("fk_compare", []) if "pos_err_mm" in r]
    if errs:
        pos = [r["pos_err_mm"] for r in errs]
        rot = [r["rot_err_deg"] for r in errs]
        print(f"   FK controller(tool0) vs URDF flange: n={len(errs)} pos err max {max(pos):.3f} mm, rot err max {max(rot):.4f} deg")
        print(f"     example: ctrl={errs[0]['controller_tool0']} urdf={errs[0]['urdf_flange_xyz']}")
    else:
        print(f"   FK compare unavailable: {(report.get('fk_compare') or [{}])[0].get('controller_tool0')}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--ip", action="append", required=True, help="控制器 IP，可重复")
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--fk-samples", type=int, default=20)
    parser.add_argument("--output", type=Path, default=None, help="原始结果 JSON（含设备信息，勿提交）")
    args = parser.parse_args(argv)

    urdf = UrdfModel(URDF)
    reports = [probe(ip, args.seconds, args.fk_samples, urdf) for ip in args.ip]
    for report in reports:
        summarize(report)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(reports, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"\n原始结果：{args.output}")
    ok = all(r.get("connected") and r.get("sampling", {}).get("all_finite") for r in reports)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
