#!/usr/bin/env python3
"""Read Robotiq 2F status, or explicitly activate from a clean reset. No FCI."""
import argparse
import json
from pathlib import Path
import sys
import time
from collections import deque

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from scripts import panda_hardware_controller as hc
from panda_deployment.lab_tasks import TASKS, DYNAMIC_TASKS


def inspect(sample):
    if not isinstance(sample, dict):
        raise RuntimeError(str(sample))
    if not 0 <= time.monotonic_ns() - sample["host_observed_monotonic_ns"] <= hc.ROBOTIQ_MAX_AGE_NS:
        raise RuntimeError("夹爪反馈过期")
    r = sample["registers"]
    if r["gFLT"]:
        return "fault_byte_nonzero"
    if r["gGTO"] > 1 or r["gOBJ"] > 3:
        return "invalid"
    if (r["gACT"], r["gSTA"], r["gGTO"]) == (0, 0, 0):
        return "reset"
    if (r["gACT"], r["gSTA"]) == (1, 1):
        return "activating"
    if hc.lab_closed(sample, time.monotonic_ns()):
        return "ready_closed"
    if hc.robotiq_ready(r):
        if r["gGTO"] and r["gOBJ"] != 3:
            return "busy_or_contact"
        if r["gGTO"] and r["gPR"] == 255:
            return "closed_endpoint_unconfirmed"
        return "ready_open" if r["gPO"] <= hc.ROBOTIQ_POSITION_TOLERANCE else "active_not_open"
    return "invalid"


def run(ros, input_type, output_type, activate, task=None):
    hc.check_gripper_topics(ros)
    samples = deque(maxlen=32)
    sub = ros.Subscriber(hc.ROBOTIQ_INPUT, input_type,
                         lambda m: samples.append(hc.gripper_feedback(m)), queue_size=8)
    pub = None
    sent = False
    last = None
    deadline = time.monotonic() + 5
    try:
        while not ros.is_shutdown() and time.monotonic() < deadline:
            count = sub.get_num_connections()
            if count > 1 or (sent and (count != 1 or pub.get_num_connections() != 1)):
                raise RuntimeError("夹爪驱动连接数量异常")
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
            if task is not None:
                dynamic = task in DYNAMIC_TASKS
                check = hc.lab_open if dynamic else hc.lab_closed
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
                raise RuntimeError(f"未确认激活并张开 {status}，请核实现场状态")
            if status != "reset":
                raise RuntimeError(f"状态 {status}，未发送任何命令")
            hc.check_gripper_owner(ros)
            if pub is None:
                pub = ros.Publisher(hc.ROBOTIQ_OUTPUT, output_type, queue_size=1, latch=False)
                continue
            if pub.get_num_connections() > 1:
                raise RuntimeError("命令话题存在多个订阅者")
            if pub.get_num_connections() != 1 or samples:
                continue
            if inspect(sample) != "reset" or ros.is_shutdown():
                raise RuntimeError("未确认复位状态")
            sent = True
            pub.publish(output_type(rACT=1, rGTO=0, rATR=0, rPR=0, rSP=0, rFR=0))
            deadline = time.monotonic() + hc.ROBOTIQ_MOVE_TIMEOUT_S
        raise RuntimeError("等待反馈超时或 ROS 关闭，未确认夹爪就绪")
    finally:
        if pub is not None:
            pub.unregister()
        sub.unregister()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--task", choices=TASKS, help="Read-only check of the required starting endpoint")
    mode.add_argument("--activate", action="store_true", help="从无故障复位状态激活，夹爪会全行程开合")
    args = parser.parse_args()
    try:
        hc.load_gripper_profile()
        import rospy
        from robotiq_2f_gripper_control.msg import Robotiq2FGripper_robot_input as Input
        from robotiq_2f_gripper_control.msg import Robotiq2FGripper_robot_output as Output
        hc.check_ros_transport(networked=True)
        if args.activate and (not sys.stdin.isatty() or input(
                "激活会全行程开合。确认无负载、手指与物体已清场，输入 activate 确认 ") != "activate"):
            return 2
        rospy.init_node("panda_gripper_init", anonymous=True, disable_rostime=True)
        return run(rospy, Input, Output, args.activate, args.task)
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print(f"panda_gripper_init: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
