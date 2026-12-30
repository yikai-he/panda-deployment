#!/usr/bin/env python3
"""Inspect Robotiq 2F status or prepare a task endpoint with confirmation. No FCI."""
import argparse
import json
from pathlib import Path
import sys
import time
from collections import deque

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from panda_deployment import gripper
from panda_deployment.control_protocol import HARDWARE_STATE_TOPIC
from panda_deployment.controller import load_lab_controller
from panda_deployment.lab_site import check_ros_transport
from panda_deployment.lab_tasks import TASKS, DYNAMIC_TASKS, session_grip


def inspect(sample):
    if not isinstance(sample, dict):
        raise RuntimeError(str(sample))
    if not 0 <= time.monotonic_ns() - sample["host_observed_monotonic_ns"] <= gripper.ROBOTIQ_MAX_AGE_NS:
        raise RuntimeError("Stale gripper feedback")
    r = sample["registers"]
    if r["gFLT"]:
        return "fault_byte_nonzero"
    if r["gGTO"] > 1 or r["gOBJ"] > 3:
        return "invalid"
    if (r["gACT"], r["gSTA"], r["gGTO"]) == (0, 0, 0):
        return "reset"
    if (r["gACT"], r["gSTA"]) == (1, 1):
        return "activating"
    if gripper.lab_closed(sample, time.monotonic_ns()):
        return "ready_closed"
    if gripper.robotiq_ready(r):
        if r["gGTO"] and r["gOBJ"] != 3:
            return "busy_or_contact"
        if r["gGTO"] and r["gPR"] == 255:
            return "closed_endpoint_unconfirmed"
        if r["gPO"] > gripper.ROBOTIQ_POSITION_TOLERANCE:
            return "active_not_open"
        return "near_open" if r["gPR"] else "ready_open"
    return "invalid"


def run(ros, input_type, output_type, activate, task=None, *, wait_open=False):
    gripper.check_gripper_topics(ros)
    samples = deque(maxlen=32)
    sub = ros.Subscriber(gripper.ROBOTIQ_INPUT, input_type,
                         lambda m: samples.append(gripper.gripper_feedback(m)), queue_size=8)
    pub = None
    sent = False
    last = None
    deadline = time.monotonic() + 5
    try:
        while not ros.is_shutdown() and time.monotonic() < deadline:
            count = sub.get_num_connections()
            if count > 1 or (sent and (count != 1 or pub.get_num_connections() != 1)):
                raise RuntimeError("Unexpected gripper driver connection count")
            if count != 1 or not samples:
                time.sleep(.01)
                continue
            sample = samples.popleft()
            status = inspect(sample)
            r = sample["registers"]
            if last != r:
                print(json.dumps(dict(status=status, raw_hex=f"0x{r['gFLT']:02X}",
                                      high=r["gFLT"] >> 4, low=r["gFLT"] & 15, **r)), flush=True)
                last = r
            if wait_open:
                if gripper.lab_open(sample, time.monotonic_ns()):
                    return 0
                if (r["gFLT"] or r["gOBJ"] in (1, 2) or status == "invalid"
                        or (r["gSTA"] == 3 and r["gPR"] != 0)):
                    raise RuntimeError(f"Unexpected gripper feedback during activation: {r}")
                continue
            if activate and (r["gOBJ"] in (1, 2) or (status == "reset" and r["gOBJ"] != 0)):
                raise RuntimeError("Contact or abnormal state during gripper activation")
            if task is not None:
                dynamic = task in DYNAMIC_TASKS
                check = gripper.lab_open if dynamic else gripper.lab_closed
                if check(sample, time.monotonic_ns()):
                    return 0
                expected = "open (gPR=0, gPO<=3)" if dynamic else "closed (gPR=255)"
                raise RuntimeError(f"{task} requires a confirmed {expected} endpoint with "
                                   f"gGTO=1 and gOBJ=3. Observed {status}. No command sent.")
            if status == "ready_open" or (not activate and status == "ready_closed"):
                return 0
            if not activate:
                return 1
            if sent:
                if status in ("reset", "activating"):
                    continue
                # gSTA may reach 3 before the fingers return to the open endpoint.
                if status == "active_not_open" and r["gGTO"] == 0 and r["gOBJ"] == 0:
                    continue
                raise RuntimeError(f"Activation and opening not confirmed ({status}). Check the gripper.")
            if status != "reset":
                raise RuntimeError(f"Gripper state {status}. No command sent.")
            gripper.check_gripper_owner(ros)
            if pub is None:
                pub = ros.Publisher(gripper.ROBOTIQ_OUTPUT, output_type, queue_size=1, latch=False)
                continue
            if pub.get_num_connections() > 1:
                raise RuntimeError("Multiple gripper command subscribers")
            if pub.get_num_connections() != 1 or samples:
                continue
            if inspect(sample) != "reset" or ros.is_shutdown():
                raise RuntimeError("Gripper reset state not confirmed")
            sent = True
            pub.publish(output_type(rACT=1, rGTO=0, rATR=0, rPR=0, rSP=0, rFR=0))
            deadline = time.monotonic() + gripper.ROBOTIQ_MOVE_TIMEOUT_S
        raise RuntimeError("Feedback timed out or ROS shut down before gripper readiness was confirmed")
    finally:
        if pub is not None:
            pub.unregister()
        sub.unregister()


def endpoint(sample, *, allow_intermediate=False):
    status = inspect(sample)
    r = sample["registers"]
    if r["gOBJ"] not in (1, 2):
        if status == "reset" and r["gOBJ"] == 0:
            return "reset"
        if gripper.lab_closed(sample, time.monotonic_ns()):
            return "closed"
        if gripper.lab_open(sample, time.monotonic_ns()):
            return "open"
        # A completed intermediate position may be held during Home, never at policy start.
        if (allow_intermediate and status == "active_not_open" and r["gGTO"] == 1
                and r["gOBJ"] == 3 and r["gCU"] == 0 and r["gPR"] == r["gPO"]
                and gripper.intermediate_position(r["gPO"])):
            return "intermediate"
        if (status == "ready_open" and r["gGTO"] == r["gOBJ"] == r["gPR"] == 0
                and r["gCU"] == 0):
            return "activation_open"
    raise RuntimeError(f"Check gripper motion, contact, fault or unconfirmed endpoint: {status} {r}")


def stable_endpoint(ros, input_type, *, allow_intermediate=False):
    gripper.check_gripper_topics(ros)
    gripper.check_gripper_owner(ros)
    code, _, graph = ros.get_master().getSystemState()
    if (code != 1 or dict(graph[0]).get(HARDWARE_STATE_TOPIC)
            or any(node in ("/panda_hardware_controller", "/robot_controller")
                   for group in graph for _, nodes in group for node in nodes)):
        raise RuntimeError("Cannot confirm previous controller exit. Check ROS nodes.")
    samples = deque(maxlen=32)
    sub = ros.Subscriber(gripper.ROBOTIQ_INPUT, input_type,
                         lambda m: samples.append(gripper.gripper_feedback(m)), queue_size=8)
    try:
        deadline = time.monotonic() + 5
        previous = None
        count = 0
        while not ros.is_shutdown() and time.monotonic() < deadline:
            connections = sub.get_num_connections()
            if connections > 1 or (count and connections != 1):
                raise RuntimeError("Unexpected gripper driver connection count")
            if connections != 1 or not samples:
                time.sleep(.01)
                continue
            sample = samples.popleft()
            current = endpoint(sample, allow_intermediate=allow_intermediate), sample["registers"]["gPO"]
            if previous is not None and current != previous:
                raise RuntimeError("Unstable gripper state")
            previous = current
            count += 1
            if count >= 3 and not samples:
                return current
        raise RuntimeError("Stable gripper feedback timed out or ROS shut down")
    finally:
        sub.unregister()


def prepare(ros, input_type, output_type, task, *, automatic=False):
    # Reject incomplete task geometry or operating settings before any actuation.
    load_lab_controller(task, None)
    speed, force = session_grip(task)
    target, position = ("open", 0) if task in DYNAMIC_TASKS else ("closed", 255)
    initial = stable_endpoint(ros, input_type, allow_intermediate=True)
    if initial[0] == target:
        print(f"{task} gripper ready_{target}, gPO={initial[1]}. No command sent.")
        return 0
    activate = initial[0] == "reset"
    action = "open" if position == 0 else "close"
    if not sys.stdin.isatty():
        raise RuntimeError(f"{task} requires a local terminal to {action}. No command sent.")
    activation = "activate with full gripper travel, then " if activate else ""
    detail = (f"{task} {initial[0]} gPO={initial[1]}. Will {activation}{action} "
              f"(rPR={position}, rSP={speed}, rFR={force}).")
    if automatic:
        print(f"Automatic initialization: {detail}", flush=True)
    elif input(f"{detail} Confirm exclusive control, stationary arm and gripper, empty jaws "
               f"and clear workspace. Type {action} to confirm: ") != action:
        raise RuntimeError("Gripper preparation not confirmed. No command sent.")
    # Re-read stable feedback immediately before acting in both modes.
    if stable_endpoint(ros, input_type, allow_intermediate=True) != initial:
        raise RuntimeError("Gripper state changed during preparation")
    if activate:
        run(ros, input_type, output_type, True)
        initial = stable_endpoint(ros, input_type)
        if initial[0] not in ("activation_open", "open"):
            raise RuntimeError("Open endpoint not confirmed after activation")

    def unchanged(sample):
        if (endpoint(sample, allow_intermediate=True), sample["registers"]["gPO"]) != initial:
            raise RuntimeError("Gripper state changed before command")

    if initial[0] != target:
        gripper.send_gripper(ros, input_type, output_type, position, speed, force,
                        precondition=unchanged)
    final, actual = stable_endpoint(ros, input_type)
    if final != target:
        raise RuntimeError(f"{task} Gripper endpoint {target} not confirmed")
    print(f"{task} gripper ready_{target}, gPO={actual}")
    return 0


def initialize_after_home(ros, input_type, output_type, task):
    """Run the MA reset/open sequence before selecting the policy endpoint."""
    if not sys.stdin.isatty():
        raise RuntimeError("Gripper reset requires a local terminal")
    load_lab_controller(task, None)
    session_grip(task)
    initial = stable_endpoint(ros, input_type, allow_intermediate=True)
    pub = ros.Publisher(gripper.ROBOTIQ_OUTPUT, output_type, queue_size=1, latch=False)

    def connected():
        if ros.is_shutdown() or pub.get_num_connections() != 1:
            raise RuntimeError("Lost exclusive gripper connection during initialization")

    try:
        until = time.monotonic() + 5
        while not ros.is_shutdown() and pub.get_num_connections() == 0 and time.monotonic() < until:
            time.sleep(.01)
        connected()
        if stable_endpoint(ros, input_type, allow_intermediate=True) != initial:
            raise RuntimeError("Gripper state changed before reset")
        print("Home complete. Resetting and activating Robotiq through full travel.", flush=True)
        for _ in range(11):
            connected()
            pub.publish(output_type(rACT=0))
            time.sleep(.05)
        time.sleep(.5)
        if stable_endpoint(ros, input_type)[0] != "reset":
            raise RuntimeError("Gripper reset not confirmed")
        connected()
        gripper.check_gripper_owner(ros)
        pub.publish(output_type(rACT=1, rGTO=1, rATR=0, rPR=0, rSP=255, rFR=5))
        time.sleep(.5)
        connected()
        # Read fresh frames after activation. Never close on an unconfirmed opening.
        run(ros, input_type, output_type, False, wait_open=True)
    finally:
        pub.unregister()
    if stable_endpoint(ros, input_type)[0] != "open":
        raise RuntimeError("Gripper opening not confirmed after activation")
    if task in DYNAMIC_TASKS:
        return 0
    return prepare(ros, input_type, output_type, task, automatic=True)


def main():
    parser = argparse.ArgumentParser(allow_abbrev=False, description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--task", choices=TASKS, help="Read-only check of the required starting endpoint")
    mode.add_argument("--prepare-task", choices=TASKS, help="Check endpoint and prompt before any motion")
    mode.add_argument("--activate", action="store_true", help="Activate from a fault-free reset state with full gripper travel")
    parser.add_argument("--auto-init", action="store_true")
    parser.add_argument("--after-home", action="store_true", help="Reset and activate after reviewed Home")
    args = parser.parse_args()
    if args.after_home and (not args.prepare_task or args.auto_init):
        parser.error("--after-home requires --prepare-task without --auto-init")
    if args.auto_init and not args.prepare_task:
        parser.error("--auto-init requires --prepare-task")
    try:
        gripper.load_gripper_profile()
        import rospy
        from robotiq_2f_gripper_control.msg import Robotiq2FGripper_robot_input as Input
        from robotiq_2f_gripper_control.msg import Robotiq2FGripper_robot_output as Output
        check_ros_transport(networked=True)
        if args.activate and (not sys.stdin.isatty() or input(
                "Activation cycles the gripper through its full travel. Confirm empty jaws and clearance. Type activate to confirm: ") != "activate"):
            return 2
        rospy.init_node("panda_gripper_init", anonymous=True, disable_rostime=True)
        if args.after_home:
            return initialize_after_home(rospy, Input, Output, args.prepare_task)
        if args.prepare_task:
            return prepare(rospy, Input, Output, args.prepare_task, automatic=args.auto_init)
        return run(rospy, Input, Output, args.activate, args.task)
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print(f"panda_gripper_init: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
