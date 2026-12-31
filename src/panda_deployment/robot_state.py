"""ROS1 state snapshots and local controller datagrams, safe to load in Python 3.8."""

import fcntl
import json
import math
import os
import socket
import stat
import tempfile
import threading
import time
import uuid
from dataclasses import asdict
from pathlib import Path

from .control_protocol import COMMAND_TTL_NS, HARDWARE_STATE_TOPIC, RobotState, decode, within_ttl

TOPIC = "/robot_cur_pose"
TOPIC_TYPES = {TOPIC: "std_msgs/Float32MultiArray", HARDWARE_STATE_TOPIC: "std_msgs/String"}
XYZ_SOCKET = Path(os.environ.get("XDG_RUNTIME_DIR") or f"/run/user/{os.getuid()}") / "panda-action-xyz.sock"
STATE_FILE = "latest.json"
LOCK_FILE = "reader.lock"
WIDTH_SCALE_M = 0.085


def parse_pose7(values):
    if not isinstance(values, (list, tuple)) or len(values) != 7:
        raise ValueError(f"{TOPIC} must contain exactly 7 values")
    if any(type(value) not in (int, float) or not math.isfinite(value) for value in values):
        raise ValueError(f"{TOPIC} values must be finite numbers")
    return [float(value) for value in values]


def gripper_ratio(width_m):
    # Allow for the representation of 0.085 in the Float32MultiArray.
    if not 0 <= width_m <= WIDTH_SCALE_M + 1e-8:
        raise ValueError("controller-reported gripper width is outside [0, 0.085] m")
    return min(width_m / WIDTH_SCALE_M, 1.0)


def private_directory(directory):
    info = directory.stat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
        raise ValueError(f"state directory must be private and owned by this user: {directory}")


def _process_start_ticks(pid):
    # /proc/<pid>/stat fields 3 (state) and 22 (starttime) follow the closing comm parenthesis.
    try:
        fields = Path(f"/proc/{pid}/stat").read_bytes().rpartition(b")")[2].split()
    except (FileNotFoundError, ProcessLookupError):
        return None
    return None if fields[0] in (b"Z", b"X", b"x") else int(fields[19])


def read_ipc_text(directory, name, limit=8192):
    private_directory(directory)
    fd = os.open(directory / name, os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW)
    with os.fdopen(fd, encoding="utf-8") as stream:
        if not stat.S_ISREG(os.fstat(stream.fileno()).st_mode):
            raise ValueError("IPC snapshot must be a regular file")
        raw = stream.read(limit + 1)
    if len(raw) > limit:
        raise ValueError("IPC snapshot is too large")
    return raw


def write_ipc_text(directory, name, text):
    private_directory(directory)
    fd, path = tempfile.mkstemp(prefix=".latest-", dir=directory)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as stream:
            stream.write(text)
        os.replace(path, directory / name)
    finally:
        if os.path.exists(path):
            os.unlink(path)


def read_snapshot(directory):
    """Read the latest ROS robot state snapshot."""
    state = json.loads(read_ipc_text(directory, STATE_FILE))
    if (not isinstance(state, dict) or state.get("schema_version") != 1
            or state.get("source") != "ros1" or state.get("topic") not in (TOPIC, HARDWARE_STATE_TOPIC)
            or state.get("reader_status") not in ("waiting", "receiving", "disconnected", "stopped")
            or not isinstance(state.get("session_id"), str) or not state["session_id"]):
        raise ValueError("invalid ROS1 state snapshot header")
    sequence = state.get("sequence")
    stamp = state.get("received_monotonic_ns")
    if type(sequence) is not int or sequence < 0 or (
        stamp is not None and (type(stamp) is not int or not 0 < stamp < 2**63)
    ) or ((sequence == 0) != (stamp is None)):
        raise ValueError("invalid ROS1 state sequence or receive timestamp")
    if "message_error" not in state or "raw_pose7" not in state:
        raise ValueError("ROS1 snapshot is missing its message fields")
    error = state["message_error"]
    if error is not None and not isinstance(error, str):
        raise ValueError("invalid ROS1 message error")
    pose = state.get("raw_pose7")
    if state["topic"] == HARDWARE_STATE_TOPIC:
        if pose is not None or "controller_state" not in state:
            raise ValueError("invalid hardware ROS1 snapshot fields")
        controller = state["controller_state"]
        if controller is not None:
            try:
                RobotState.from_payload(controller)
            except TypeError as exc:
                raise ValueError("invalid hardware ROS1 snapshot state") from exc
        elif sequence and error is None:
            raise ValueError("hardware ROS1 snapshot is missing its controller state")
    elif pose is not None:
        state["raw_pose7"] = parse_pose7(pose)
    elif sequence and error is None:
        raise ValueError("ROS1 snapshot is missing its pose")
    if state["reader_status"] == "receiving" and not sequence:
        raise ValueError("receiving status requires a ROS1 sample")
    counters = ("valid_messages", "invalid_messages", "continuity")
    if any(type(state.get(k)) is not int or state[k] < 0 for k in counters):
        raise ValueError("invalid ROS1 receive counters")
    if state["valid_messages"] + state["invalid_messages"] != sequence:
        raise ValueError("inconsistent ROS1 receive counters")
    for key in ("receive_hz", "mean_interval_ms", "min_interval_ms", "max_interval_ms"):
        if key not in state:
            raise ValueError("ROS1 snapshot is missing interval statistics")
        value = state[key]
        if value is not None and (type(value) not in (int, float) or not math.isfinite(value) or value < 0):
            raise ValueError("invalid ROS1 interval statistics")
    pid, start_ticks = state.get("reader_pid"), state.get("reader_start_ticks")
    if pid is not None or start_ticks is not None:
        if type(pid) is not int or not 0 < pid < 2**31 or type(start_ticks) is not int or start_ticks < 0:
            raise ValueError("invalid ROS1 reader process identity")
    if state["reader_status"] != "stopped":
        fd = os.open(directory / LOCK_FILE, os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW)
        try:
            try:
                fcntl.flock(fd, fcntl.LOCK_SH | fcntl.LOCK_NB)
            except BlockingIOError:
                # A replacement may hold the lock before it publishes its waiting snapshot.
                if pid is not None and _process_start_ticks(pid) != start_ticks:
                    state["reader_status"] = "exited"
            else:
                state["reader_status"] = "exited"
        finally:
            os.close(fd)
    return state


class LatestStateWriter:
    """One writer per private run directory, with atomic latest-only snapshots."""

    def __init__(self, directory, *, topic=TOPIC):
        if topic not in TOPIC_TYPES:
            raise ValueError(f"unsupported robot state topic: {topic}")
        self.directory = Path(directory)
        self.mutex = threading.Lock()
        self.lock_fd = None
        self.first_ns = None
        self.state = {
            "schema_version": 1, "source": "ros1", "topic": topic,
            "session_id": uuid.uuid4().hex, "reader_status": "waiting", "sequence": 0,
            "received_monotonic_ns": None, "raw_pose7": None, "message_error": None,
            "valid_messages": 0, "invalid_messages": 0, "continuity": 0,
            "receive_hz": None, "mean_interval_ms": None, "min_interval_ms": None,
            "max_interval_ms": None,
        }
        if topic == HARDWARE_STATE_TOPIC:
            self.state["controller_state"] = None
        self.controller_id = None
        self.controller_sequence = 0
        self.retired_controllers = set()

    def __enter__(self):
        private_directory(self.directory)
        fd = os.open(self.directory / LOCK_FILE, os.O_CREAT | os.O_WRONLY | os.O_NOFOLLOW, 0o600)
        try:
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise BlockingIOError(exc.errno, "ROS state Reader already running", self.directory) from exc
            pid = os.getpid()
            start_ticks = _process_start_ticks(pid)
            if start_ticks is not None:
                self.state.update(reader_pid=pid, reader_start_ticks=start_ticks)
            self._publish()
        except BaseException:
            os.close(fd)
            raise
        self.lock_fd = fd
        return self

    def _publish(self):
        write_ipc_text(self.directory, STATE_FILE, json.dumps(self.state, allow_nan=False, separators=(",", ":")))

    def _controller_state(self, wire):
        controller = decode(wire)
        if not isinstance(controller, RobotState):
            raise ValueError("expected a robot_state message")
        if controller.session_id in self.retired_controllers:
            raise ValueError("retired hardware controller session")
        if controller.session_id == self.controller_id:
            if controller.sequence <= self.controller_sequence:
                raise ValueError("duplicate or out-of-order hardware state")
        elif self.controller_id is not None:
            self.retired_controllers.add(self.controller_id)
            self.state["continuity"] += 1
        self.controller_id, self.controller_sequence = controller.session_id, controller.sequence
        return asdict(controller)

    def receive(self, values):
        with self.mutex:
            if self.lock_fd is None:
                return
            now = time.monotonic_ns()
            state = self.state
            previous = state["received_monotonic_ns"]
            state["sequence"] += 1
            if previous is None:
                self.first_ns = now
            else:
                interval_ms = (now - previous) / 1e6
                mean_ms = (now - self.first_ns) / (state["sequence"] - 1) / 1e6
                minimum = state["min_interval_ms"]
                state.update(
                    mean_interval_ms=mean_ms, receive_hz=1000 / mean_ms if mean_ms else None,
                    min_interval_ms=interval_ms if minimum is None else min(interval_ms, minimum),
                    max_interval_ms=max(interval_ms, state["max_interval_ms"] or 0),
                )
            pose = None
            error = None
            if state["topic"] == HARDWARE_STATE_TOPIC:
                state["controller_state"] = None
            try:
                if state["topic"] == TOPIC:
                    pose = parse_pose7(values)
                    gripper_ratio(pose[6])
                else:
                    controller = self._controller_state(values)
                    state["controller_state"] = controller
                    if not controller["valid"]:
                        raise ValueError("hardware controller reported invalid measurements")
            except (ValueError, OverflowError, RecursionError) as exc:
                error = str(exc)
                state["continuity"] += 1
            state["invalid_messages" if error else "valid_messages"] += 1
            state.update(reader_status="receiving", received_monotonic_ns=now,
                         raw_pose7=pose, message_error=error)
            self._publish()

    def mark_disconnected(self):
        with self.mutex:
            if self.lock_fd is not None and self.state["reader_status"] == "receiving":
                self.state["reader_status"] = "disconnected"
                self.state["continuity"] += 1
                self._publish()

    def __exit__(self, *_exc):
        with self.mutex:
            try:
                self.state["reader_status"] = "stopped"
                self._publish()
            finally:
                os.close(self.lock_fd)
                self.lock_fd = None


def bind_controller(resources):
    private_directory(XYZ_SOCKET.parent)
    channel = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    resources.append(channel.close)
    channel.bind(str(XYZ_SOCKET))
    resources.append(lambda: XYZ_SOCKET.unlink(missing_ok=True))
    channel.setblocking(False)
    return channel


def send_command(data, *, timeout=1.0):
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as channel:
        channel.settimeout(timeout)
        channel.sendto(data, str(XYZ_SOCKET))


def valid_task(task):
    return (len(task) == 3 and task[0] > 0 and all(0 <= value <= 255 for value in task[1:]))


def grant_message(session, stamp, task):
    return " ".join(map(str, (session, stamp, *task))).encode("ascii")


def poll_xyz_access(channel, session, stop):
    """Read a bounded batch. Stop overrides earlier grants and ends the poll immediately."""
    grant = None
    for _ in range(16):
        try:
            data, _ = channel.recvfrom(128)
        except BlockingIOError:
            break
        if data == b"stop":
            stop.set()
            return None
        fields = data.split()
        if (session and len(fields) == 5 and fields[0] == session.encode("ascii")
                and all(field.isdigit() for field in fields[1:])):
            stamp, *task = map(int, fields[1:])
            if within_ttl(time.monotonic_ns(), stamp, COMMAND_TTL_NS) and valid_task(task):
                grant = task
    return grant
