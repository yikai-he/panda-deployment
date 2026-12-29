#!/usr/bin/env python3
"""Read ROS state or send one SAC action for preview or controller-authorized XYZ motion."""

import argparse
import json
import sys
import threading
import time
import uuid
from collections import deque
from dataclasses import asdict
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / "src"))

from panda_deployment.control_protocol import (
    ACTION_PREVIEW_RESULT_TOPIC, ACTION_PREVIEW_TOPIC, ACTION_PREVIEW_TTL_NS, HARDWARE_RESULT_TOPIC,
    HARDWARE_STATE_TOPIC, PERIOD_NS, PUSH_TASK, RegistrationHold, ActionPreview, MotionResult, decode, encode,
)
from panda_deployment.lab_tasks import LAB_POLICY_IDS, STREAM_POLICIES
from panda_deployment.task_progress import episode_outcome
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


def live_policy_rows(path, *, latest=False, preview_only=False, on_record=None):
    """Tail complete rows written after opening, including rows invalidating an observation."""
    def extract(line):
        row = json.loads(line)
        if on_record is not None:
            on_record(row)
        if preview_only and row.get("execution_disabled") is True and row.get("scheduler") == "tracking":
            return row.get("controller_preview") or {}
        return row.get("registration_hold") or row.get("policy") or {}

    with path.open("rb") as stream:
        end = stream.seek(0, 2)
        if end:
            stream.seek(end - 1)
            partial = stream.read(1) != b"\n"
        else:
            partial = False
        while True:
            start = stream.tell()
            line = stream.readline()
            if not line.endswith(b"\n"):
                stream.seek(start)
                yield None
                continue
            if partial:
                partial = False  # Ignore a row whose write began before invocation.
                continue
            policy = extract(line)
            if policy.get("decision_skipped") is True:
                policy = None
            if latest or (preview_only and policy and policy.get("execution_disabled") is True):
                # Consume the latest complete row at this decision tick, including invalidation rows.
                while True:
                    start = stream.tell()
                    newer = stream.readline()
                    if not newer.endswith(b"\n"):
                        stream.seek(start)
                        break
                    next_policy = extract(newer)
                    if next_policy.get("decision_skipped") is not True:
                        policy = next_policy
            yield policy


def valid_policy(policy, max_age_ns=ACTION_PREVIEW_TTL_NS):
    stamp = policy.get("action_ready_monotonic_ns")
    return (policy.get("execution_mode") == "inference_only" and policy.get("action_valid") is True
            and type(stamp) is int and 0 <= time.monotonic_ns() - stamp <= max_age_ns)


def wait_for_policy_action(path, ros, *, require_armed=False):
    deadline = time.monotonic() + 10
    with_policy = live_policy_rows(path, preview_only=not require_armed)
    try:
        while time.monotonic() < deadline and not ros.is_shutdown():
            policy = next(with_policy)
            if policy is None:
                time.sleep(0.01)
            elif not require_armed and policy.get("execution_disabled") is True:
                stamp = policy.get("sample_ns")
                if (type(stamp) is int and 0 <= time.monotonic_ns() - stamp <= 200_000_000
                        and (policy.get("robot_state") or {}).get("controller_status") == "disarmed"):
                    return policy
            elif valid_policy(policy) and (not require_armed or
                                          (policy.get("robot_state") or {}).get("controller_status") == "armed"):
                return policy
    finally:
        with_policy.close()
    raise RuntimeError("no new valid inference-only SAC action in the live log within 10 s")


def fresh_controller_snapshot(directory, *statuses):
    snapshot = read_snapshot(directory)
    state = snapshot.get("controller_state")
    stamp = snapshot["received_monotonic_ns"]
    if (snapshot["topic"] == HARDWARE_STATE_TOPIC and snapshot["reader_status"] == "receiving"
            and snapshot["message_error"] is None and state and state["valid"]
            and state["controller_status"] in statuses and stamp is not None
            and 0 <= time.monotonic_ns() - stamp <= ACTION_PREVIEW_TTL_NS):
        return snapshot
    return None


def session_results(results, session):
    """Drain decoded motion results for this session, leaving sequence checks to the caller."""
    while results:
        try:
            result = decode(results.popleft())
        except (ValueError, RecursionError, OverflowError):
            continue
        if isinstance(result, MotionResult) and result.session_id == session:
            yield result


def connection_issue(endpoints):
    """Report the observed count from the same check that failed."""
    for endpoint in endpoints:
        count = endpoint.get_num_connections()
        if count != 1:
            topic = getattr(endpoint, "resolved_name", None) or getattr(endpoint, "name", "unknown")
            return f"ROS topic {topic} expected 1 connection, got {count}"
    return None


def wait_for_xyz_result(ros, publisher, subscriber, results, request, wire):
    deadline = time.monotonic() + 65
    next_heartbeat = 0.0
    while time.monotonic() < deadline and not ros.is_shutdown():
        for result in session_results(results, request.session_id):
            if result.command_sequence == request.state_sequence:
                return asdict(result)
        issue = connection_issue((publisher, subscriber))
        if issue:
            raise RuntimeError(f"{issue} while waiting for XYZ motion result")
        now = time.monotonic()
        if now >= next_heartbeat:
            publisher.publish(wire)  # The accepted request is now a keepalive, never another submission.
            next_heartbeat = now + 0.1
        time.sleep(0.01)
    raise RuntimeError("no XYZ motion result received")


def wait_for_action_receipt(ros, replies, request):
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline and not ros.is_shutdown():
        if not replies:
            time.sleep(0.01)
            continue
        try:
            reply = json.loads(replies.popleft())
        except (ValueError, RecursionError):
            continue
        if (not isinstance(reply, dict) or reply.get("request_id") != request.request_id
                or reply.get("session_id") != request.session_id or reply.get("state_sequence") != request.state_sequence):
            continue
        if request.execute_xyz:
            if reply.get("xyz_receipt") is True and type(reply.get("accepted")) is bool:
                return reply
        elif reply.get("execution_disabled") is True and type(reply.get("preview_accepted")) is bool:
            return reply
    raise RuntimeError("no XYZ submission receipt received" if request.execute_xyz else "no action preview result received")


def fresh_task_decision(policy, now):
    if not policy or policy.get("finish") is not None or policy.get("observation_valid") is not True:
        return False
    if policy.get("task") not in LAB_POLICY_IDS.values():
        return valid_policy(policy, max_age_ns=PERIOD_NS * 5)
    sample, ready = policy.get("sample_ns"), policy.get("action_ready_monotonic_ns")
    return (policy.get("execution_mode") == "inference_only" and policy.get("source") in ("native_sac", "bc")
            and type(sample) is int and type(ready) is int and sample <= ready <= now
            and now - sample <= 200_000_000 and policy.get("action_valid") is True)


def send_task_actions(ros, pub, endpoints, replies, results, directory, live_log, initial, *, rows=None, record=None):
    """Stream distinct live decisions and return the single terminal task result."""
    snapshot = initial["controller_state"]
    session = snapshot["session_id"]
    first_sequence = snapshot["sequence"]
    sent = {}
    last_sequence = first_sequence - 1
    last_reply = None
    draining = False
    deadline = time.monotonic() + 10
    next_read_ns = 0
    if rows is None:
        rows = live_policy_rows(live_log, latest=True)
    while time.monotonic() < deadline and not ros.is_shutdown():
        while replies:
            try:
                reply = json.loads(replies.popleft())
            except (ValueError, RecursionError):
                continue
            if (not isinstance(reply, dict) or reply.get("xyz_receipt") is not True or reply.get("session_id") != session
                    or type(reply.get("state_sequence")) is not int or type(reply.get("accepted")) is not bool
                    or reply["state_sequence"] not in sent or reply.get("request_id") != sent[reply["state_sequence"]]
                    or (last_reply and reply["state_sequence"] <= last_reply["state_sequence"])
                    or (reply["accepted"] and (type(reply.get("task_steps_remaining")) is not int
                                               or reply["task_steps_remaining"] < 0))):
                continue
            if record:
                record("receipt", reply)
            print(json.dumps(reply), flush=True)
            if reply["accepted"]:
                last_reply = reply
                draining = not reply["task_steps_remaining"]
                deadline = time.monotonic() + 10
            elif reply.get("rejection_reason") != "expired_or_unknown_xyz_state":
                if last_reply is None:
                    return {**reply, "episode_outcome": "action_rejected", "task_success": None}
                draining = True
        for result in session_results(results, session):
            if (result.command_sequence in sent
                    and (not last_reply or result.command_sequence >= last_reply["state_sequence"])):
                receipt = last_reply if last_reply and last_reply["state_sequence"] == result.command_sequence else {}
                return {**receipt, "motion_result": asdict(result),
                        "episode_outcome": episode_outcome(result.status, result.reason),
                        "task_success": True if result.status == "stopped" and result.reason == "task_success" else None}
        issue = connection_issue(endpoints)
        if issue:
            raise RuntimeError(f"{issue} during SAC task")
        now = time.monotonic_ns()
        if not draining and now >= next_read_ns:
            policy = next(rows)
            if policy and policy.get("registration_wait") is True:
                snap = fresh_controller_snapshot(directory, "moving")
                current = snap and snap["controller_state"]
                stamp = policy.get("tick_ns")
                if (current and type(stamp) is int and 0 <= now - stamp <= 200_000_000
                        and 0 <= now - snap["received_monotonic_ns"] <= 200_000_000
                        and session == current["session_id"] == policy.get("controller")
                        and initial["session_id"] == snap["session_id"] == policy.get("reader")
                        and current.get("task_start_sequence") == policy.get("start") == snapshot.get("task_start_sequence")
                        and current["sequence"] > last_sequence and policy.get("task") in LAB_POLICY_IDS.values()):
                    hold = RegistrationHold(session, current["sequence"], policy["start"], policy["task"])
                    pub.publish(encode(hold))
                    next_read_ns = time.monotonic_ns() + PERIOD_NS
                    last_sequence = current["sequence"]
                    deadline = time.monotonic() + 10
                    if record:
                        record("registration_wait", asdict(hold))
            elif fresh_task_decision(policy, time.monotonic_ns()):
                state = fresh_controller_snapshot(directory, "armed", "moving")
                if state is not None:
                    observed = policy.get("robot_state") or {}
                    sequence = observed.get("controller_sequence")
                    if (observed.get("status") == "ok" and observed.get("controller_status") in ("armed", "moving")
                            and observed.get("reader_session_id") == initial["session_id"] == state["session_id"]
                            and observed.get("controller_session_id") == session == state["controller_state"]["session_id"]
                            and observed.get("pause_sequence") == state["controller_state"].get("pause_sequence")
                            and type(sequence) is int and last_sequence < sequence <= state["controller_state"]["sequence"]):
                        request = ActionPreview(session, sequence, uuid.uuid4().hex,
                                                policy["action"],
                                                execute_xyz=True, task=True,
                                                resume_sequence=observed.get("pause_sequence"),
                                                stop_step=policy.get("stop_step"),
                                                pad_calibration_id=policy.get("pad_calibration_id"),
                                                tcp_offset_ee_m=policy.get("tcp_offset_ee_m") if policy.get("task") in STREAM_POLICIES else None,
                                                policy_task=None if policy.get("task") == PUSH_TASK else policy.get("task"))
                        sent[sequence] = request.request_id
                        pub.publish(encode(request))
                        published = time.monotonic_ns()
                        next_read_ns = published + PERIOD_NS
                        if record:
                            record("sent", dict(session_id=session, state_sequence=sequence,
                                                request_id=request.request_id, task=policy.get("task"),
                                                action=request.action, sample_ns=policy.get("sample_ns"),
                                                action_ready_monotonic_ns=policy["action_ready_monotonic_ns"],
                                                published_monotonic_ns=published,
                                                ready_to_publish_ms=(published - policy["action_ready_monotonic_ns"]) / 1e6,
                                                stop_step=request.stop_step))
                        last_sequence = sequence
        # Limit publications, not empty reads of the local policy log. Keep
        # processing replies and stop results while the rate limit is active.
        time.sleep(0.01 if draining or now < next_read_ns else 0.002)
    raise RuntimeError("no fresh SAC actions or terminal task result received within 10 s")


def send_action_preview(ros, string_type, directory, *, action=None, live_log=None, execute_xyz=False, task=False, record=None,
                        wait_task=None):
    if execute_xyz and live_log is None:
        raise ValueError("XYZ execution requires a fresh live Policy action")
    replies, results = deque(maxlen=8), deque(maxlen=8)
    sub = ros.Subscriber(ACTION_PREVIEW_RESULT_TOPIC, string_type, lambda msg: replies.append(msg.data), queue_size=1)
    pub = result_sub = None
    try:
        pub = ros.Publisher(ACTION_PREVIEW_TOPIC, string_type, queue_size=1)
        endpoints = [pub, sub]
        if execute_xyz:
            result_sub = ros.Subscriber(HARDWARE_RESULT_TOPIC, string_type,
                                        lambda msg: results.append(msg.data), queue_size=1)
            endpoints.append(result_sub)
        deadline = time.monotonic() + 3
        while True:
            issue = connection_issue(endpoints)
            if not issue:
                break
            if time.monotonic() >= deadline or ros.is_shutdown():
                raise RuntimeError(f"{issue} during controller connection")
            time.sleep(0.01)
        status = "armed" if execute_xyz else "disarmed"
        if execute_xyz:
            if task and wait_task is not None:
                ready, rows = wait_task(endpoints)
            else:
                if task:
                    rows = live_policy_rows(live_log, latest=True)
                    next(rows)  # Seek to EOF before authorization, including a possible first-frame success.
                print("Waiting for one local Policy authorization on the control computer", file=sys.stderr, flush=True)
                deadline = time.monotonic() + 10
                while True:
                    ready = fresh_controller_snapshot(directory, status)
                    if ready is not None:
                        break
                    if time.monotonic() >= deadline or ros.is_shutdown():
                        raise RuntimeError("no fresh armed state received within 10 s")
                    time.sleep(0.01)
            if task:
                return send_task_actions(ros, pub, endpoints, replies, results, directory, live_log, ready, rows=rows, record=record)
        policy = wait_for_policy_action(live_log, ros, require_armed=execute_xyz) if live_log is not None else None
        snapshot = fresh_controller_snapshot(directory, status)
        if snapshot is None:
            raise RuntimeError(f"a fresh, {status} hardware state from the existing ROS Reader is required")
        state = snapshot["controller_state"]
        sequence = state["sequence"]
        if policy is not None:
            observed = policy.get("robot_state") or {}
            sequence = observed.get("controller_sequence")
            if (observed.get("status") != "ok" or observed.get("reader_session_id") != snapshot["session_id"]
                    or observed.get("controller_session_id") != state["session_id"]
                    or type(sequence) is not int or not 0 < sequence <= state["sequence"]):
                raise RuntimeError("the Policy action is not associated with the current hardware Reader session")
            action = policy["action"]
        task_label = policy.get("task") if policy is not None else None
        request = ActionPreview(state["session_id"], sequence, uuid.uuid4().hex, action, execute_xyz=execute_xyz,
                                policy_task=None if task_label == PUSH_TASK else task_label)
        if ros.is_shutdown():
            raise RuntimeError("ROS shut down before submission")
        issue = connection_issue(endpoints)
        if issue:
            raise RuntimeError(f"{issue} before submission")
        wire = encode(request)
        pub.publish(wire)
        reply = wait_for_action_receipt(ros, replies, request)
        if execute_xyz and reply["accepted"]:
            reply["motion_result"] = wait_for_xyz_result(ros, pub, result_sub, results, request, wire)
        return reply
    finally:
        if pub is not None:
            pub.unregister()
        if result_sub is not None:
            result_sub.unregister()
        sub.unregister()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--state-dir", type=Path, required=True, help="existing private local directory")
    parser.add_argument("--topic", choices=TOPIC_TYPES, default=TOPIC, help="ROS state topic to subscribe to")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--inspect", action="store_true", help="print the latest IPC snapshot without ROS")
    mode.add_argument("--preview-action", type=float, nargs=4, metavar=("X", "Y", "Z", "GRIPPER"),
                      help="send four normalized values for a single preview")
    mode.add_argument("--preview-log", type=Path, help="preview a fresh live_results.jsonl action or async Lab-v3 frames.jsonl candidate")
    mode.add_argument("--execute-xyz-log", type=Path, help="submit the next live Policy action after local XYZ authorization")
    mode.add_argument("--execute-task-log", type=Path, help="run the locally authorized bounded 4D task")
    args = parser.parse_args(argv)
    try:
        if args.inspect:
            state = read_snapshot(args.state_dir)
            stamp = state["received_monotonic_ns"]
            state["state_age_ms"] = None if stamp is None else (time.monotonic_ns() - stamp) / 1e6
            print(json.dumps(state, indent=2))
        elif any(value is not None for value in (args.preview_action, args.preview_log, args.execute_xyz_log, args.execute_task_log)):
            import rospy
            from std_msgs.msg import String

            rospy.init_node("panda_action_preview", argv=[sys.argv[0]], anonymous=True,
                            disable_rosout=True, disable_rostime=True)
            execute_xyz = args.execute_xyz_log is not None or args.execute_task_log is not None

            def send(record=None):
                return send_action_preview(rospy, String, args.state_dir, action=args.preview_action,
                                           live_log=args.preview_log or args.execute_xyz_log or args.execute_task_log,
                                           execute_xyz=execute_xyz, task=args.execute_task_log is not None, record=record)

            if args.execute_task_log:
                from panda_deployment.experiment_log import log_execution
                result = log_execution(args.execute_task_log, send)
            else:
                result = send()
            print(json.dumps(result, indent=2))
            if execute_xyz:
                motion = result.get("motion_result", {})
                if args.execute_task_log is not None:
                    return int(result.get("episode_outcome") not in ("horizon", "success"))
                return int(motion.get("status") != "completed")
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
