#!/usr/bin/env python3
"""Read ROS robot state locally or send one SAC action for remote preview."""

import argparse
import json
import sys
import threading
import time
import uuid
from collections import deque
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / "src"))

from panda_deployment.control_protocol import (
    ACTION_PREVIEW_RESULT_TOPIC, ACTION_PREVIEW_TOPIC, ACTION_PREVIEW_TTL_NS, HARDWARE_STATE_TOPIC,
    ActionPreview, encode,
)
from panda_deployment.robot_state import TOPIC, TOPIC_TYPES, LatestStateWriter, read_snapshot


def run_reader(directory, topic=TOPIC):
    import rospy
    if topic == TOPIC:
        from std_msgs.msg import Float32MultiArray as Message
    else:
        from std_msgs.msg import String as Message

    stop = threading.Event()
    failures = []
    subscriber = None
    try:
        with LatestStateWriter(directory, topic=topic) as writer:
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

            subscriber = rospy.Subscriber(topic, Message, receive, queue_size=1)
            print(f"Subscribed to {topic}; local state in {directory}", flush=True)
            while not stop.wait(0.05) and not rospy.is_shutdown():
                if subscriber.get_num_connections() == 0:
                    writer.mark_disconnected()
            if failures:
                raise failures[0]
    finally:
        if subscriber is not None:
            subscriber.unregister()


def wait_for_policy_action(path, ros):
    deadline = time.monotonic() + 10
    with path.open("rb") as stream:
        end = stream.seek(0, 2)
        if end:
            stream.seek(end - 1)
            partial = stream.read(1) != b"\n"
        else:
            partial = False
        while time.monotonic() < deadline and not ros.is_shutdown():
            start = stream.tell()
            line = stream.readline()
            if not line.endswith(b"\n"):
                stream.seek(start)
                time.sleep(0.01)
                continue
            if partial:
                partial = False  # Ignore a row whose write began before invocation.
                continue
            policy = json.loads(line).get("policy") or {}
            stamp = policy.get("action_ready_monotonic_ns")
            if (policy.get("execution_mode") == "inference_only" and policy.get("action_valid") is True
                    and type(stamp) is int and 0 <= time.monotonic_ns() - stamp <= ACTION_PREVIEW_TTL_NS):
                return policy
    raise RuntimeError("no new valid inference-only SAC action in the live log within 10 s")


def send_action_preview(ros, string_type, directory, *, action=None, live_log=None):
    replies = deque(maxlen=8)
    sub = ros.Subscriber(ACTION_PREVIEW_RESULT_TOPIC, string_type, lambda msg: replies.append(msg.data), queue_size=1)
    pub = None
    try:
        pub = ros.Publisher(ACTION_PREVIEW_TOPIC, string_type, queue_size=1)
        deadline = time.monotonic() + 3
        while (pub.get_num_connections(), sub.get_num_connections()) != (1, 1):
            if time.monotonic() >= deadline or ros.is_shutdown():
                raise RuntimeError("expected one controller with action preview enabled")
            time.sleep(0.01)
        policy = wait_for_policy_action(live_log, ros) if live_log is not None else None
        snapshot = read_snapshot(directory)
        state = snapshot.get("controller_state")
        stamp = snapshot["received_monotonic_ns"]
        if (snapshot["topic"] != HARDWARE_STATE_TOPIC or snapshot["reader_status"] != "receiving"
                or snapshot["message_error"] is not None or not state or not state["valid"]
                or state["controller_status"] != "disarmed" or stamp is None
                or not 0 <= time.monotonic_ns() - stamp <= ACTION_PREVIEW_TTL_NS):
            raise RuntimeError("a fresh, disarmed hardware state from the existing ROS Reader is required")
        sequence = state["sequence"]
        if policy is not None:
            observed = policy.get("robot_state") or {}
            sequence = observed.get("controller_sequence")
            if (observed.get("status") != "ok" or observed.get("reader_session_id") != snapshot["session_id"]
                    or observed.get("controller_session_id") != state["session_id"]
                    or type(sequence) is not int or not 0 < sequence <= state["sequence"]):
                raise RuntimeError("the Policy action is not associated with the current hardware Reader session")
            action = policy["action"]
        request = ActionPreview(state["session_id"], sequence, uuid.uuid4().hex, action)
        if ros.is_shutdown() or (pub.get_num_connections(), sub.get_num_connections()) != (1, 1):
            raise RuntimeError("action preview connection changed before submission")
        pub.publish(encode(request))
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline and not ros.is_shutdown():
            if not replies:
                time.sleep(0.01)
                continue
            try:
                reply = json.loads(replies.popleft())
            except (ValueError, RecursionError):
                continue
            if (isinstance(reply, dict) and reply.get("request_id") == request.request_id
                    and reply.get("session_id") == request.session_id and reply.get("state_sequence") == sequence
                    and reply.get("execution_disabled") is True and type(reply.get("preview_accepted")) is bool):
                return reply
        raise RuntimeError("no action preview result received")
    finally:
        sub.unregister()
        if pub is not None:
            pub.unregister()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--state-dir", type=Path, required=True, help="existing private local directory")
    parser.add_argument("--topic", choices=TOPIC_TYPES, default=TOPIC, help="ROS state topic to subscribe to")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--inspect", action="store_true", help="print the latest IPC snapshot without ROS")
    mode.add_argument("--preview-action", type=float, nargs=4, metavar=("X", "Y", "Z", "GRIPPER"),
                      help="send four normalized values for a single preview")
    mode.add_argument("--preview-log", type=Path, help="send the next valid inference-only action from live_results.jsonl")
    args = parser.parse_args(argv)
    try:
        if args.inspect:
            state = read_snapshot(args.state_dir)
            stamp = state["received_monotonic_ns"]
            state["state_age_ms"] = None if stamp is None else (time.monotonic_ns() - stamp) / 1e6
            print(json.dumps(state, indent=2))
        elif args.preview_action is not None or args.preview_log is not None:
            import rospy
            from std_msgs.msg import String

            rospy.init_node("panda_action_preview", argv=[sys.argv[0]], anonymous=True,
                            disable_rosout=True, disable_rostime=True)
            result = send_action_preview(rospy, String, args.state_dir, action=args.preview_action,
                                         live_log=args.preview_log)
            print(json.dumps(result, indent=2))
            return int(not result["preview_accepted"])
        else:
            run_reader(args.state_dir, args.topic)
    except KeyboardInterrupt:
        return 0
    except Exception as exc:
        print(f"ROS state reader: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
