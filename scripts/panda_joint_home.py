#!/usr/bin/env python3
"""Independent arm-only Home. Offline unless --execute is explicitly supplied."""

import argparse
import json
import os
from pathlib import Path
import signal
import sys
from dataclasses import asdict

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from panda_deployment.franky_motion import Limits, measured_velocity_limit_m_s, open_robot
from panda_deployment.franky_sdk import check_sdk
from panda_deployment.joint_home import HOME_Q, JointRoute, joint_motion, run_home


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, prog="panda_reset --joint-home")
    parser.add_argument("--config", type=Path, help="reviewed joint corridor JSON")
    parser.add_argument("--limits", type=Path, help="current hardware limits JSON")
    parser.add_argument("--start-q", type=float, nargs=7, help="offline J1..J7 sample (rad)")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true", help="offline only (default)")
    mode.add_argument("--check-sdk", action="store_true", help="check native motion constructors without Robot")
    mode.add_argument("--execute", action="store_true", help="connect to FCI and require live confirmation")
    parser.add_argument("--confirm-fci-and-collision-settings", action="store_true",
                        help="exclusive FCI, approved uniform thresholds and tool setup verified")
    args = parser.parse_args(argv)
    if (args.config is None) != (args.limits is None):
        parser.error("provide both --config and --limits")
    if (args.execute or args.start_q or args.check_sdk) and not args.config:
        parser.error("--config and --limits required")
    if args.execute and args.start_q:
        parser.error("execution only accepts live robot state")
    if args.execute and not (args.confirm_fci_and_collision_settings and sys.stdin.isatty()):
        parser.error("execution needs a local terminal and --confirm-fci-and-collision-settings")
    preview = dict(home_id="button-open-360", target_q_rad=HOME_Q, execution_disabled=not args.execute,
                   gripper_commands=False, route_checked=False)
    if args.config:
        limits = Limits.load(args.limits, require_approved_dynamics=True)
        route = JointRoute.load(args.config)
        preview.update(route=asdict(route), limits=asdict(limits),
                       dynamics_factors=route.joint_dynamics_factors,
                       measured_ee_speed_limit_m_s=measured_velocity_limit_m_s(limits))
        if args.start_q:
            route.check_position(args.start_q)
            preview["delta_q_rad"] = [q - start for q, start in zip(HOME_Q, args.start_q)]
    if args.check_sdk or args.execute:
        if not check_sdk()["matches_target_python_abi_and_versions"]:
            raise RuntimeError("requires CPython 3.8, franky-panda 0.9.1 and libfranka 0.9.2")
        import franky
        joint_motion(franky, route)
        franky.JointPositionStopMotion()
        preview["sdk_constructors_checked"] = True
    print(json.dumps(preview, indent=2, allow_nan=False), flush=True)
    if not args.execute:
        return 0
    address = os.environ.get("PANDA_ROBOT_ADDRESS", "").strip()
    if not address:
        raise ValueError("set PANDA_ROBOT_ADDRESS locally")
    if (Path(os.environ.get("XDG_RUNTIME_DIR") or f"/run/user/{os.getuid()}") / "panda-action-xyz.sock").exists():
        raise RuntimeError("controller socket exists; verify exclusive ownership before connecting")

    def confirm():
        return input("Verify the live start, full arm/tool clearance, secured gripper and site stop. "
                     "Type joint-home to move: ").strip() == "joint-home"

    def emit(event, **details):
        print(json.dumps(dict(event=event, **details), allow_nan=False), flush=True)

    def interrupt(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    sdk, robot = open_robot(limits, address)
    run_home(sdk, robot, limits, route, confirm, emit)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (Exception, KeyboardInterrupt) as exc:
        print(f"Joint Home aborted: {type(exc).__name__}: {exc}", file=sys.stderr)
        sys.exit(1)
