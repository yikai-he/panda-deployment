#!/usr/bin/env python3
"""Read legacy ROS state or isolated SAC Mock state into a private snapshot."""

import argparse
import json
import sys
import threading
import time
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / "src"))

from panda_deployment.robot_state import TOPIC, LatestStateWriter, read_snapshot
from panda_deployment.sac_mock_ros import check_topic, mock_topics


def run_reader(directory, mock_namespace=None):
    import rospy
    from std_msgs.msg import Float32MultiArray
    if mock_namespace is None:
        topic, message_type = TOPIC, Float32MultiArray
    else:
        from std_msgs.msg import String
        topic, message_type = mock_topics(mock_namespace)[0], String

    stop = threading.Event()
    failures = []
    subscriber = None
    try:
        with LatestStateWriter(directory, topic=topic) as writer:
            rospy.init_node("panda_deployment_state_reader", anonymous=True,
                            disable_rosout=True, disable_rostime=True)
            rospy.on_shutdown(stop.set)
            if mock_namespace is not None:
                check_topic(rospy, topic)

            def receive(msg):
                if not stop.is_set():
                    try:
                        writer.receive(msg.data)
                    except OSError as exc:
                        failures.append(exc)
                        stop.set()

            subscriber = rospy.Subscriber(topic, message_type, receive, queue_size=1)
            print(f"Subscribed to {topic}; local state in {directory}", flush=True)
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
    parser.add_argument("--mock-namespace", help="read versioned Mock state in this namespace")
    args = parser.parse_args(argv)
    try:
        if args.inspect:
            topic = mock_topics(args.mock_namespace)[0] if args.mock_namespace is not None else TOPIC
            state = read_snapshot(args.state_dir, topic=topic)
            stamp = state["received_monotonic_ns"]
            state["state_age_ms"] = None if stamp is None else (time.monotonic_ns() - stamp) / 1e6
            if topic != TOPIC and state["controller_state"] is not None:
                state["controller_state"] = json.loads(state["controller_state"])
            print(json.dumps(state, indent=2))
        else:
            run_reader(args.state_dir, args.mock_namespace)
    except KeyboardInterrupt:
        return 0
    except Exception as exc:
        print(f"ROS state reader: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
