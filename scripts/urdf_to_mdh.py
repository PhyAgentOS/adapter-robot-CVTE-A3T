#!/usr/bin/env python3
"""由厂商 URDF 推导 A3-T 的 Modified DH 参数，并与 URDF 正运动学对比（验收第 14 项）。

约定：^{i-1}T_i = Rx(alpha_{i-1}) · Tx(a_{i-1}) · Rz(theta0_i + q_i) · Tz(d_i)；
末端为法兰（gripper_base 坐标系，即控制器 tool0）。推导方法见 src/robots_cvte_a3t/mdh.py。

用法（仓库根目录）：
    python scripts/urdf_to_mdh.py                # 打印参数表和 YAML 片段
    python scripts/urdf_to_mdh.py --check 2000   # 随机关节角对比 MDH 与 URDF 正运动学
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from robots_cvte_a3t.constants import ARM_JOINTS, JOINT_LIMITS  # noqa: E402
from robots_cvte_a3t.mdh import FLANGE_LINK, from_urdf  # noqa: E402
from robots_cvte_a3t.urdf_fk import UrdfModel  # noqa: E402

URDF = ROOT / "assets" / "urdf" / "carm_a3t.urdf"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--urdf", type=Path, default=URDF)
    parser.add_argument("--check", type=int, default=1000, help="随机对比组数，0 表示不对比")
    args = parser.parse_args(argv)

    model = from_urdf(args.urdf)
    print("Modified DH (Craig)：^{i-1}T_i = Rx(alpha_{i-1}) Tx(a_{i-1}) Rz(theta0_i + q_i) Tz(d_i)\n")
    print(f"{'i':>2} {'joint':>7} {'alpha_{i-1} rad':>16} {'a_{i-1} m':>12} {'theta0_i rad':>14} {'d_i m':>10}")
    for i, (name, row) in enumerate(zip(ARM_JOINTS, model.rows), start=1):
        print(f"{i:>2} {name:>7} {row.alpha:>+16.6f} {row.a:>+12.6f} {row.theta0:>+14.6f} {row.d:>+10.6f}")
    np.set_printoptions(precision=6, suppress=True)
    print("\n底座系 -> frame 0：\n", model.base)
    print("frame 6 -> 法兰（gripper_base / tool0）：\n", model.tool)

    print("\nconfig/vr.example.yaml 的 mdh 字段：")
    for key in ("alpha", "a", "d", "theta0"):
        values = ", ".join(f"{getattr(r, key):.6f}" for r in model.rows)
        print(f"  {'theta_offset' if key == 'theta0' else key}: [{values}]")

    if args.check:
        urdf = UrdfModel(args.urdf)
        rng = np.random.default_rng(0)
        worst_p = worst_r = 0.0
        for _ in range(args.check):
            q = [rng.uniform(*JOINT_LIMITS[j]) for j in ARM_JOINTS]
            a = urdf.link_poses(dict(zip(ARM_JOINTS, q)))[FLANGE_LINK]
            b = model.fk(q)
            worst_p = max(worst_p, float(np.linalg.norm(a[:3, 3] - b[:3, 3])))
            rel = a[:3, :3].T @ b[:3, :3]
            worst_r = max(worst_r, float(np.arccos(np.clip((np.trace(rel) - 1) / 2, -1, 1))))
        print(f"\n对比 {args.check} 组随机关节角：位置最大误差 {worst_p:.2e} m，姿态最大误差 {worst_r:.2e} rad")
        if worst_p > 1e-9 or worst_r > 1e-7:
            print("FAIL: MDH 与 URDF 正运动学不一致", file=sys.stderr)
            return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
