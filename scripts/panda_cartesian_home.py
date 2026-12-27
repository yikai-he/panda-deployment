#!/usr/bin/env python3
"""Old MA Cartesian Home. No hardware connection without explicit execution."""
import argparse
import json
import logging
import os
from pathlib import Path
import signal
import time
from contextlib import contextmanager, nullcontext
import sys
from dataclasses import asdict, replace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from panda_deployment.cartesian_home import (
    DIRECT_HOME_START_LIMIT_DEG, HOME, LAB_TASK_START, XYZW, home_orientation, factors, home_motion, run_home,
)
from panda_deployment.franky_motion import LAB_REACH_FACTOR, Limits, open_robot
from panda_deployment.franky_sdk import check_sdk
from panda_deployment.home_trace import HomeTrace
from panda_deployment.lab_tasks import DYNAMIC_TASKS
from panda_deployment.reach_warnings import EventLog, ReachWarnings


@contextmanager
def gripper_guard(task):
    import rospy
    from robotiq_2f_gripper_control.msg import Robotiq2FGripper_robot_input as Input
    from panda_deployment import gripper
    from scripts.panda_gripper_init import stable_endpoint
    from scripts.panda_hardware_controller import check_ros_transport

    check_ros_transport(networked=True)

    gripper.load_gripper_profile()
    rospy.init_node("panda_task_home", anonymous=True, disable_rostime=True, disable_signals=True)
    expected = gripper.lab_open if task in DYNAMIC_TASKS else gripper.lab_closed
    if stable_endpoint(rospy, Input)[0] != ("open" if task in DYNAMIC_TASKS else "closed"):
        raise RuntimeError("unexpected task gripper endpoint")
    latest = None
    failed = False

    def receive(msg):
        nonlocal latest, failed
        sample = gripper.gripper_feedback(msg)
        now = time.monotonic_ns()
        if not expected(sample, now) or (latest is not None and not expected(latest, now)):
            failed = True
        latest = sample

    sub = rospy.Subscriber(gripper.ROBOTIQ_INPUT, Input, receive, queue_size=8)

    def check():
        if (failed or rospy.is_shutdown() or sub.get_num_connections() != 1
                or not expected(latest, time.monotonic_ns())):
            raise RuntimeError("lost task gripper endpoint during Home preparation")

    try:
        until = time.monotonic() + 5
        while latest is None and not rospy.is_shutdown() and time.monotonic() < until:
            time.sleep(.01)
        check()
        yield check
        check()
    finally:
        sub.unregister()


def confirm_startup(kind):
    from panda_deployment.gripper import check_gripper_owner
    import rospy
    action = "仅转动第七关节" if kind == "wrist" else "直线返回任务 Home"
    if input(f"将{action}。确认现场已核验整条路径、线缆、空载夹爪及工装净空，输入 {kind} 确认 ") != kind:
        return False
    check_gripper_owner(rospy)
    return True


def main(argv=None):
    parser = argparse.ArgumentParser(allow_abbrev=False, description=__doc__, prog="panda_reset --cartesian-home")
    parser.add_argument("--task", choices=("reach", *DYNAMIC_TASKS))
    parser.add_argument("--reviewed-home", action="store_true")
    parser.add_argument("--wrist-zero", action="store_true", help="return open Button tool to MA zero yaw using J7 only")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true", help="offline configuration preview (default)")
    mode.add_argument("--check-sdk", action="store_true", help="construct motion and stop without Robot")
    mode.add_argument("--prepare-controller", action="store_true",
                      help="prepare task Home with live gripper monitoring and local route confirmation")
    mode.add_argument("--execute-direct", dest="execute", action="store_true",
                      help="move once after automatic checks, without another prompt")
    parser.add_argument("--confirm-fci-and-collision-settings", action="store_true",
                        help="exclusive FCI, approved collision thresholds and tool setup verified")
    args = parser.parse_args(argv)
    if args.execute or args.prepare_controller != args.reviewed_home:
        parser.error("Home motion quarantined after unexpected joint motion. Do not retry.")
    if args.prepare_controller and args.task is None:
        parser.error("--prepare-controller needs an explicit --task")
    args.execute = args.execute or args.prepare_controller
    if args.execute and not (args.confirm_fci_and_collision_settings and sys.stdin.isatty()):
        parser.error("execution needs a local terminal and --confirm-fci-and-collision-settings")
    args.task = args.task or "reach"
    if args.wrist_zero and args.task != "button":
        parser.error("--wrist-zero requires --task button")
    route = LAB_TASK_START
    # The reviewed exception is specific to one Button invocation.
    trial = os.environ.get("PANDA_BUTTON_ALL_JOINTS_TRIAL", "0")
    if trial not in ("0", "1", "j7-2", "lab"):
        parser.error("PANDA_BUTTON_ALL_JOINTS_TRIAL must be 0, 1, j7-2 or lab")
    all_joints = trial != "0"
    if all_joints or os.environ.get("PANDA_BUTTON_J7_TRIAL") == "1":
        if args.task != "button":
            parser.error("Wrist trial applies only to Button")
        route = replace(route, measured_j7_limit_rad_s=2.0 if trial in ("j7-2", "lab") else .5)
        if all_joints:
            route = replace(route, measured_j1_j6_limit_rad_s=.5)
        if trial == "lab":
            route = replace(route, wrist_factor=LAB_REACH_FACTOR, wrist_angular_limit_rad_s=2.)
    limits = Limits.lab_task(args.task)
    preview = dict(task=args.task, controller_startup=args.prepare_controller and not args.wrist_zero,
                   wrist_zero=args.wrist_zero, home_id="ma-cartesian", target_ee_base_m=HOME,
                   target_xyzw=XYZW if args.wrist_zero else home_orientation(limits),
                   reference="Absolute", execution_disabled=not args.execute,
                   gripper_commands=False, route_checked=False, configuration_path=limits.configuration_path,
                   tcp_workspace_min_base_m=limits.tcp_workspace[0],
                   tcp_workspace_max_base_m=limits.tcp_workspace[1],
                   dynamics_factors=factors(limits), measured_ee_speed_limit_m_s=limits.max_speed,
                   measured_ee_speed_warning_m_s=limits.measured_ee_speed_warning_m_s,
                   timeout_s=limits.timeout, tracking_error_limit_m=limits.tracking_error_limit_m,
                   torque_threshold_nm=limits.torque_threshold, force_threshold_n=limits.force_threshold,
                   route=dict(**asdict(route), start_orientation_limit_deg=DIRECT_HOME_START_LIMIT_DEG,
                              workspace_min_base_m=limits.workspace_min,
                              workspace_max_base_m=limits.workspace_max))
    if args.check_sdk:
        if not check_sdk()["matches_target_python_abi_and_versions"]:
            raise RuntimeError("requires CPython 3.8, franky-panda 0.9.1 and libfranka 0.9.2")
        import franky
        for field in ("F_T_EE", "O_T_EE_c", "O_ddP_EE_c", "joint_contact", "joint_collision",
                      "cartesian_contact", "cartesian_collision"):
            if not hasattr(franky.RobotState, field):
                raise RuntimeError(f"missing Franky RobotState.{field}")
        home_motion(franky, limits)
        franky.CartesianPoseStopMotion()
        from panda_deployment.task_wrist import WristTransfer
        # Exercise the actual binding and read back a synthetic absolute pose.
        # This object is discarded in this SDK-only process.
        q = (0., 0., 0., -2., 0., 2., .7)
        WristTransfer(q, (*q[:6], .6), (0., 0., 0., 1.), q, route.wrist_factor).motion(franky)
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
    trace = HomeTrace("button_zero" if args.wrist_zero else args.task, route)
    events = EventLog(logging.getLogger("panda.cartesian_home"))
    try:
        warnings = ReachWarnings(lambda level, event, **data: events.send(
            dict(severity=level, event=event, **data)))
        with gripper_guard(args.task) if args.prepare_controller else nullcontext() as monitor:
            sdk, robot = open_robot(limits, address, reviewed_task=args.task)
            run_home(sdk, robot, limits, route, emit, warnings=warnings, trace=trace,
                     startup_confirm=confirm_startup if args.prepare_controller else None, monitor=monitor,
                     wrist_zero=args.wrist_zero)
    finally:
        error = sys.exc_info()[1]
        if error is not None and trace.preview is not None:
            print(f"Wrist preparation aborted: {error}", file=sys.stderr, flush=True)
        events.close()
        try:
            summary = trace.save(Path(__file__).resolve().parents[1] / "outputs", error)
            if summary:
                emit("wrist_trace", **summary)
        except Exception as exc:
            print(f"Wrist trace unavailable: {exc}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (Exception, KeyboardInterrupt) as exc:
        print(f"Cartesian Home aborted: {type(exc).__name__}: {exc}", file=sys.stderr)
        sys.exit(1)
