"""命令行入口 robot-cvte-a3t。

    robot-cvte-a3t probe --config config/robot.yaml          # 只读：连接、打印一帧状态、断开
    robot-cvte-a3t probe --fake
    robot-cvte-a3t run --config config/robot.yaml            # 作为 Dora 节点运行（tick -> state，action/master_state -> 命令）
    robot-cvte-a3t run --fake --role follower                # 不接硬件，用 FakeCArm
"""

from __future__ import annotations

import argparse
import json
import logging
import sys

from .config import load_config
from .driver import CvteA3tDriver
from .fake import FakeCArm


def _build_driver(args: argparse.Namespace) -> CvteA3tDriver:
    ip = args.ip if args.ip is not None or not args.fake else "fake"
    config = load_config(
        args.config,
        ip=ip,
        role=args.role,
        control_mode=getattr(args, "control_mode", None),
        safe_limits=getattr(args, "safe_limits", None),
        max_joint_speed=getattr(args, "max_joint_speed", None),
        approach_once=True if getattr(args, "approach_once", False) else None,
    )
    factory = (lambda ip: FakeCArm(ip, role=config.role)) if args.fake else None
    return CvteA3tDriver(config, sdk_factory=factory)


def cmd_probe(args: argparse.Namespace) -> int:
    driver = _build_driver(args)
    driver.config.control_mode = "keep"  # probe 只读，任何情况下都不切模式
    if driver.is_follower:
        # 只读探针不启动跟踪流
        driver._start_worker = False  # noqa: SLF001
    driver.connect()
    try:
        state = driver.get_state()
        print(
            json.dumps(
                {
                    "ip": driver.config.ip,
                    "role": driver.config.role,
                    "joints": dict(zip(state.name, [round(v, 6) for v in state.position])),
                    "safe_limits": driver.safe_limits_source,
                    "limits": {k: [round(s.min_position, 6), round(s.max_position, 6)] for k, s in driver.specs.items()},
                    "outside_safe": driver.outside_safe,
                },
                ensure_ascii=False,
            )
        )
    finally:
        driver.disconnect()
    return 0


def cmd_run(args: argparse.Namespace) -> int:
    from forge_robot import run_dora_robot_node

    driver = _build_driver(args)
    driver.connect()
    return run_dora_robot_node(driver, joint_order=driver.joint_order, is_follower=driver.is_follower, debug=args.debug)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="robot-cvte-a3t", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    for name in ("probe", "run"):
        p = sub.add_parser(name)
        p.add_argument("--config", default=None, help="YAML 配置（顶层键 robot），见 config/robot.example.yaml")
        p.add_argument("--ip", default=None)
        p.add_argument("--role", choices=("follower", "master"), default=None)
        p.add_argument("--fake", action="store_true", help="不接硬件，使用 FakeCArm")
        p.add_argument("--debug", action="store_true")
        if name == "run":
            p.add_argument(
                "--control-mode",
                dest="control_mode",
                choices=("keep", "position", "mit", "teach"),
                default=None,
                help="从臂：keep / position / mit；主臂：keep / teach（拖动模式，断开时恢复）",
            )
            p.add_argument(
                "--safe-limits",
                dest="safe_limits",
                choices=("site", "controller"),
                default=None,
                help="从臂命令范围：site=现场安全范围（默认）；controller=只用控制器限位（同构遥操时与主臂一致）",
            )
            p.add_argument(
                "--max-joint-speed",
                dest="max_joint_speed",
                type=float,
                default=None,
                help="rad/s，从臂正常跟随时目标的最大变化速率（默认 2.0，上限 3.0）",
            )
            p.add_argument(
                "--approach-once",
                dest="approach_once",
                action="store_true",
                help="只在启动对齐时慢速逼近一次，之后目标大跳也按 max_joint_speed 跟随（同构遥操用）",
            )
    args = parser.parse_args(argv)
    logging.basicConfig(
        level=logging.DEBUG if args.debug else logging.INFO,
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )
    return {"probe": cmd_probe, "run": cmd_run}[args.command](args)


if __name__ == "__main__":
    sys.exit(main())
