#!/usr/bin/env python3
"""Read /robot_cur_pose into a private, local latest-state file."""

import argparse
import json
import sys
import threading
import time
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / "src"))

from panda_deployment.robot_state import TOPIC, LatestStateWriter, read_snapshot


def run_reader(directory):
    import rospy
    from std_msgs.msg import Float32MultiArray

    stop = threading.Event()
    failures = []
    subscriber = None
    try:
        with LatestStateWriter(directory) as writer:
            rospy.init_node("panda_deployment_state_reader", anonymous=True,
                            disable_rosout=True, disable_rostime=True)
            rospy.on_shutdown(stop.set)

            def receive(msg):
                if not stop.is_set():
                    try:
                        writer.receive(msg.data)
                    except OSError as exc:
                        failures.append(exc)
                        stop.set()

            subscriber = rospy.Subscriber(TOPIC, Float32MultiArray, receive, queue_size=1)
            print(f"Subscribed to {TOPIC}; local state in {directory}", flush=True)
            while not stop.wait(0.05) and not rospy.is_shutdown():
                if subscriber.get_num_connections() == 0:
                    writer.mark_disconnected()
            if failures:
                raise failures[0]
    finally:
        if subscriber is not None:
            subscriber.unregister()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--state-dir", type=Path, required=True, help="existing private local directory")
    parser.add_argument("--inspect", action="store_true", help="print the latest IPC snapshot without ROS")
    args = parser.parse_args(argv)
    try:
        if args.inspect:
            state = read_snapshot(args.state_dir)
            stamp = state["received_monotonic_ns"]
            state["state_age_ms"] = None if stamp is None else (time.monotonic_ns() - stamp) / 1e6
            print(json.dumps(state, indent=2))
        else:
            run_reader(args.state_dir)
    except KeyboardInterrupt:
        return 0
    except Exception as exc:
        print(f"ROS state reader: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
