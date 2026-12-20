#!/usr/bin/env python3
"""Old MA Cartesian Home. No hardware connection without explicit execution."""
import argparse
import json
import os
from pathlib import Path
import signal
import sys
from dataclasses import asdict

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from panda_deployment.cartesian_home import CartesianRoute, HOME, MA_FACTOR, XYZW, factors, home_motion, run_home
from panda_deployment.franky_motion import Limits, open_robot
from panda_deployment.franky_sdk import check_sdk


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, prog="panda_reset --cartesian-home")
    parser.add_argument("--home-review", help="site review reference for built-in MA20")
    parser.add_argument("--config", type=Path, help="reviewed Cartesian Home workspace JSON")
    parser.add_argument("--limits", type=Path, help="site hardware limits JSON")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true", help="offline configuration preview (default)")
    mode.add_argument("--check-sdk", action="store_true", help="construct motion and stop without Robot")
    mode.add_argument("--execute", action="store_true", help="connect to FCI and require live confirmation")
    parser.add_argument("--confirm-fci-and-collision-settings", action="store_true",
                        help="exclusive FCI, approved collision thresholds and tool setup verified")
    args = parser.parse_args(argv)
    if (args.config or args.execute or args.home_review) and not args.limits:
        parser.error("provide --limits")
    if args.check_sdk and not args.limits:
        parser.error("--check-sdk requires --limits")
    if args.execute and not (args.confirm_fci_and_collision_settings and sys.stdin.isatty()):
        parser.error("execution needs a local terminal and --confirm-fci-and-collision-settings")
    preview = dict(home_id="ma-cartesian", target_ee_base_m=HOME, target_xyzw=XYZW,
                   reference="Absolute", ma_factor_cap=MA_FACTOR, execution_disabled=not args.execute,
                   gripper_commands=False, route_checked=False)
    if args.limits:
        limits = Limits.load(args.limits, require_approved_dynamics=True)
        preview.update(dynamics_factors=factors(limits),
                       measured_ee_speed_limit_m_s=limits.max_speed, timeout_s=limits.timeout,
                       tracking_error_limit_m=limits.tracking_error_limit_m,
                       torque_threshold_nm=limits.torque_threshold, force_threshold_n=limits.force_threshold)
    if args.config or args.home_review or (args.limits and not args.check_sdk):
        route = CartesianRoute.resolve(limits, args.config, args.home_review, preview=not args.execute)
        preview["route"] = asdict(route)
    if args.execute or args.check_sdk:
        if not check_sdk()["matches_target_python_abi_and_versions"]:
            raise RuntimeError("requires CPython 3.8, franky-panda 0.9.1 and libfranka 0.9.2")
        import franky
        for field in ("F_T_EE", "O_T_EE_c", "O_ddP_EE_c", "joint_contact", "joint_collision",
                      "cartesian_contact", "cartesian_collision"):
            if not hasattr(franky.RobotState, field):
                raise RuntimeError(f"missing Franky RobotState.{field}")
        home_motion(franky, limits)
        franky.CartesianPoseStopMotion()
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
        return input("Verify the live start, full arm/tool sweep, secured gripper and site stop. "
                     "Type cartesian-home to move: ").strip() == "cartesian-home"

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
        print(f"Cartesian Home aborted: {type(exc).__name__}: {exc}", file=sys.stderr)
        sys.exit(1)
