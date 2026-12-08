"""Transfer fresh Mock commands and receipts between private IPC and ROS1."""

import fcntl
import os
import threading
import time

from .control_protocol import CommandReceipt, RobotCommand, decode, encode
from .robot_state import private_directory, read_ipc_text, read_snapshot, write_ipc_text
from .sac_mock_ros import COMMAND_FILE, MOCK_LIMITS, RECEIPT_FILE, check_topic, mock_topics


def current_mock_state(directory, state_topic):
    snapshot = read_snapshot(directory, topic=state_topic)
    stamp = snapshot["received_monotonic_ns"]
    if (snapshot["reader_status"] != "receiving" or snapshot["message_error"] is not None or stamp is None
            or not 0 <= time.monotonic_ns() - stamp <= MOCK_LIMITS.max_state_age_ns):
        raise ValueError("no fresh Mock state in the selected Reader snapshot")
    state = decode(snapshot["controller_state"])
    if not state.valid or state.controller_status not in ("disarmed", "mock_active"):
        raise ValueError("Mock controller state does not accept candidates")
    return state


def forward_candidate(directory, state_topic, wire, publish):
    command = decode(wire)
    if not isinstance(command, RobotCommand):
        raise ValueError("IPC candidate must contain robot_command")
    if command.target_gripper_width_m is not None:
        raise ValueError("Mock bridge only forwards Cartesian targets")
    state = current_mock_state(directory, state_topic)
    if command.session_id != state.session_id:
        raise ValueError("candidate targets a different Mock controller session")
    if (command.valid_for_ns > MOCK_LIMITS.max_command_validity_ns
            or not 0 <= time.time_ns() - command.timestamp_ns < command.valid_for_ns):
        raise ValueError("candidate validity interval is invalid or expired")
    publish(encode(command))
    return command


def run_bridge(ros, string_type, directory, namespace):
    private_directory(directory)
    flags = os.O_CREAT | os.O_WRONLY | os.O_NOFOLLOW | os.O_NONBLOCK
    with os.fdopen(os.open(directory / "mock-bridge.lock", flags, 0o600), "wb") as lock:
        try:
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError("an SAC Mock bridge already owns this IPC directory") from exc
        _bridge_loop(ros, string_type, directory, namespace)


def _bridge_loop(ros, string_type, directory, namespace):
    state_topic, command_topic, receipt_topic = mock_topics(namespace)
    for topic in (state_topic, command_topic, receipt_topic):
        check_topic(ros, topic)
    stop = threading.Event()
    errors = []
    ros.on_shutdown(stop.set)
    pub = ros.Publisher(command_topic, string_type, queue_size=1)

    def receive(msg):
        if stop.is_set():
            return
        try:
            receipt = decode(msg.data)
            if not isinstance(receipt, CommandReceipt):
                raise ValueError("expected command_receipt")
            write_ipc_text(directory, RECEIPT_FILE, encode(receipt))
        except (ValueError, RecursionError, OverflowError) as exc:
            ros.logwarn("Ignoring invalid Mock receipt: %s", exc)
        except OSError as exc:
            errors.append(exc)
            stop.set()

    subscriber = ros.Subscriber(receipt_topic, string_type, receive, queue_size=8)
    last_wire = None
    try:
        while not stop.wait(0.01) and not ros.is_shutdown():
            if pub.get_num_connections() == 0:
                continue
            try:
                wire = read_ipc_text(directory, COMMAND_FILE)
            except FileNotFoundError:
                continue
            if wire == last_wire:
                continue
            last_wire = wire
            try:
                forward_candidate(directory, state_topic, wire, pub.publish)
            except (FileNotFoundError, ValueError, RecursionError, OverflowError) as exc:
                ros.logwarn("Mock bridge did not forward candidate: %s", exc)
        if errors:
            raise errors[0]
    finally:
        subscriber.unregister()
        pub.unregister()
