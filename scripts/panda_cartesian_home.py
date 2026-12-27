#!/usr/bin/env python3
"""Old MA Cartesian Home. No hardware connection without explicit execution."""
import argparse
import json
import logging
import os
from pathlib import Path
import signal
import sys
from dataclasses import asdict

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from panda_deployment.cartesian_home import (
    DIRECT_HOME_START_LIMIT_DEG, HOME, LAB_TASK_START, home_orientation, factors, home_motion, run_home,
)
from panda_deployment.franky_motion import Limits, open_robot
from panda_deployment.franky_sdk import check_sdk
from panda_deployment.reach_warnings import EventLog, ReachWarnings


def main(argv=None):
    parser = argparse.ArgumentParser(allow_abbrev=False, description=__doc__, prog="panda_reset --cartesian-home")
    parser.add_argument("--task", choices=("reach", "button"), default="reach")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true", help="offline configuration preview (default)")
    mode.add_argument("--check-sdk", action="store_true", help="construct motion and stop without Robot")
    mode.add_argument("--execute-direct", dest="execute", action="store_true",
                      help="move once after automatic checks, without another prompt")
    parser.add_argument("--confirm-fci-and-collision-settings", action="store_true",
                        help="exclusive FCI, approved collision thresholds and tool setup verified")
    args = parser.parse_args(argv)
    if args.execute and not (args.confirm_fci_and_collision_settings and sys.stdin.isatty()):
        parser.error("execution needs a local terminal and --confirm-fci-and-collision-settings")
    limits = Limits.lab_task(args.task)
    preview = dict(home_id="ma-cartesian", target_ee_base_m=HOME, target_xyzw=home_orientation(limits),
                   reference="Absolute", execution_disabled=not args.execute,
                   gripper_commands=False, route_checked=False, configuration_path=limits.configuration_path,
                   tcp_workspace_min_base_m=limits.tcp_workspace[0],
                   tcp_workspace_max_base_m=limits.tcp_workspace[1],
                   dynamics_factors=factors(limits), measured_ee_speed_limit_m_s=limits.max_speed,
                   measured_ee_speed_warning_m_s=limits.measured_ee_speed_warning_m_s,
                   timeout_s=limits.timeout, tracking_error_limit_m=limits.tracking_error_limit_m,
                   torque_threshold_nm=limits.torque_threshold, force_threshold_n=limits.force_threshold,
                   route=dict(**asdict(LAB_TASK_START), start_orientation_limit_deg=DIRECT_HOME_START_LIMIT_DEG,
                              workspace_min_base_m=limits.workspace_min,
                              workspace_max_base_m=limits.workspace_max))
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

    def emit(event, **details):
        print(json.dumps(dict(event=event, **details), allow_nan=False), flush=True)

    def interrupt(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    sdk, robot = open_robot(limits, address)
    events = EventLog(logging.getLogger("panda.cartesian_home"))
    try:
        warnings = ReachWarnings(lambda level, event, **data: events.send(
            dict(severity=level, event=event, **data)))
        run_home(sdk, robot, limits, LAB_TASK_START, emit, warnings=warnings)
    finally:
        events.close()
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (Exception, KeyboardInterrupt) as exc:
        print(f"Cartesian Home aborted: {type(exc).__name__}: {exc}", file=sys.stderr)
        sys.exit(1)
