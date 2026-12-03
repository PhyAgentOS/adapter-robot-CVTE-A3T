#!/usr/bin/env python3
"""同构控制误差统计（验收第 12 项）：比较 follower、sim 相对 master 的关节姿态。

参考姿态：master 关节角裁剪到从臂的跟随范围（--limits，须与数据流中 safety_clip 和从臂驱动一致）：
- controller（默认，同构遥操）：控制器限位内缩 0.05 rad；
- safe：现场安全范围 constants.SAFE_LIMITS_DEG。
另外报告 master 超出该范围的时间占比。

方法：
1. 把三路按时间插值到同一时间轴（20 ms）；
2. 对每一路，在 0–500 ms 范围内搜索使误差最小的跟随延迟；
3. 按该延迟对齐后，分"运动中"和"静止"（参考关节速度 < 0.02 rad/s）统计
   6 个关节的误差（rad）：中位数、p95、最大值；夹爪单独统计（m，仿真的参考裁到 0–0.074 m）。

用法：
    python compare_homomorphic.py validation_output/homomorphic_real.jsonl
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "src"))

from robots_cvte_a3t.constants import ARM_JOINTS, GRIPPER_LIMITS, JOINT_LIMITS, SAFE_LIMITS  # noqa: E402

JOINTS = list(ARM_JOINTS)
LIMIT_MARGIN = 0.05  # rad，与驱动 limit_margin 默认值相同
LIMITS = {
    "controller": {j: (JOINT_LIMITS[j][0] + LIMIT_MARGIN, JOINT_LIMITS[j][1] - LIMIT_MARGIN) for j in JOINTS},
    "safe": dict(SAFE_LIMITS),
}


def load(path: Path) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    rows: dict[str, list[tuple[float, list[float]]]] = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        rec = json.loads(line)
        pos = dict(zip(rec["name"], rec["position"]))
        if not all(j in pos for j in JOINTS):
            continue
        rows.setdefault(rec["src"], []).append((rec["t"], [pos[j] for j in JOINTS] + [pos.get("gripper", np.nan)]))
    out = {}
    for src, items in rows.items():
        items.sort()
        out[src] = (np.array([t for t, _ in items]), np.array([v for _, v in items]))
    return out


def resample(t: np.ndarray, v: np.ndarray, grid: np.ndarray) -> np.ndarray:
    return np.stack([np.interp(grid, t, v[:, k]) for k in range(v.shape[1])], axis=1)


def stats(err: np.ndarray) -> dict:
    if err.size == 0:
        return {"n": 0}
    return {
        "n": int(err.shape[0]),
        "median": round(float(np.median(err)), 5),
        "p95": round(float(np.percentile(err, 95)), 5),
        "max": round(float(np.max(err)), 5),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("jsonl", type=Path)
    parser.add_argument("--output", type=Path, default=None, help="汇总 JSON，默认与输入同名 _summary.json")
    parser.add_argument("--limits", choices=tuple(LIMITS), default="controller", help="从臂跟随范围，须与数据流一致")
    args = parser.parse_args(argv)
    lo_lim = np.array([LIMITS[args.limits][j][0] for j in JOINTS])
    hi_lim = np.array([LIMITS[args.limits][j][1] for j in JOINTS])
    data = load(args.jsonl)
    if "master" not in data:
        print("没有 master 数据", file=sys.stderr)
        return 1
    tm, vm_raw = data["master"]
    outside = np.any((vm_raw[:, :6] < lo_lim - 1e-9) | (vm_raw[:, :6] > hi_lim + 1e-9), axis=1)
    vm = vm_raw.copy()
    vm[:, :6] = np.clip(vm[:, :6], lo_lim, hi_lim)
    summary: dict = {
        "input": args.jsonl.name,
        "sources": {k: int(len(v[0])) for k, v in data.items()},
        "reference": f"master 裁剪到从臂跟随范围（{args.limits}）",
        "master_outside_limits_fraction": round(float(np.mean(outside)), 4),
    }
    for src in ("follower", "sim"):
        if src not in data:
            continue
        ts, vs = data[src]
        lo, hi = max(tm[0], ts[0]) + 0.6, min(tm[-1], ts[-1])
        if hi <= lo:
            continue
        grid = np.arange(lo, hi, 0.02)
        best = None
        for lag in np.arange(0.0, 0.501, 0.01):
            master = resample(tm, vm, grid - lag)
            err = np.abs(resample(ts, vs, grid)[:, :6] - master[:, :6]).max(axis=1)
            score = float(np.median(err))
            if best is None or score < best[0]:
                best = (score, lag)
        lag = best[1]
        master = resample(tm, vm, grid - lag)
        follow = resample(ts, vs, grid)
        speed = np.abs(np.gradient(master[:, :6], 0.02, axis=0)).max(axis=1)
        joint_err = np.abs(follow[:, :6] - master[:, :6]).max(axis=1)
        grip_ref = np.clip(master[:, 6], *GRIPPER_LIMITS) if src == "sim" else master[:, 6]
        grip_err = np.abs(follow[:, 6] - grip_ref)
        rest = speed < 0.02
        summary[src] = {
            "lag_ms": int(round(lag * 1000)),
            "joint_err_rad_all": stats(joint_err),
            "joint_err_rad_rest": stats(joint_err[rest]),
            "joint_err_rad_moving": stats(joint_err[~rest]),
            "gripper_err_m": stats(grip_err[np.isfinite(grip_err)]),
        }
    output = args.output or args.jsonl.with_name(args.jsonl.stem + "_summary.json")
    output.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
