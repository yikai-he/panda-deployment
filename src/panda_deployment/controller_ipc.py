"""Local Unix datagrams for controller grants, stops and reset requests."""

import errno
import json
import logging
import socket
import tempfile
import time
from contextlib import contextmanager, suppress
from pathlib import Path

from .control_protocol import COMMAND_TTL_NS, within_ttl
from .robot_state import XYZ_SOCKET, private_directory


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
    return not task or (len(task) == 3 and task[0] > 0 and all(0 <= value <= 255 for value in task[1:]))


def grant_message(stamp, task):
    return " ".join(map(str, (stamp, *task))).encode("ascii")


def poll_xyz_access(channel, arm, stop, *, grant_after_ns=0, reset=None, allow_preview=False):
    """Read a bounded batch. Stop overrides earlier grants and ends the poll immediately."""
    grant = None
    for _ in range(16):
        try:
            data, address = channel.recvfrom(128)
        except BlockingIOError:
            break
        if data == b"stop":
            stop.set()
            return None
        fields = data.split()
        if len(fields) in (1, 4):
            if arm and all(field.isdigit() for field in fields):
                stamp, *task = map(int, fields)
                if stamp > grant_after_ns and within_ttl(time.monotonic_ns(), stamp, COMMAND_TTL_NS) and valid_task(task):
                    grant = task
            continue
        if allow_preview and address and len(fields) == 2 and fields[0] == b"preview-reset":
            if reset is None:
                send_reset_preview(channel, address, {"error": "controller has no reset configuration loaded"})
            else:
                reset.queue_preview(address, fields[1])
            continue
        if len(fields) != 3 or fields[0] not in (b"reset", b"confirm-reset"):
            continue
        stamp = int(fields[1]) if fields[1].isdigit() else 0
        if not stamp or not within_ttl(time.monotonic_ns(), stamp, COMMAND_TTL_NS):
            continue
        if fields[0] == b"confirm-reset":
            if not allow_preview or not address:
                continue
            if reset is None:
                send_reset_preview(channel, address, {"error": "reset preview is no longer available"})
            else:
                reset.confirm(address, stamp, fields[2])
        elif reset is not None:
            if fields[2] == reset.digest:
                reset.request(stamp)
            else:
                logging.getLogger("rosout.panda_hardware").warning("Episode reset refused: route digest mismatch")
    return grant


def send_reset_preview(channel, address, result):
    try:
        channel.sendto(json.dumps(result, allow_nan=False, separators=(",", ":")).encode("utf-8"), address)
    except OSError as exc:
        if exc.errno == errno.EMSGSIZE:
            with suppress(OSError):
                channel.sendto(b'{"error":"reset route exceeds the local preview message size"}', address)


@contextmanager
def reset_reply_channel():
    private_directory(XYZ_SOCKET.parent)
    with tempfile.TemporaryDirectory(prefix="pr-", dir=XYZ_SOCKET.parent) as directory:
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as channel:
            channel.bind(str(Path(directory) / "reply"))
            channel.connect(str(XYZ_SOCKET))
            yield channel


def read_reset_reply(channel):
    result = json.loads(channel.recv(1024 * 1024))
    if "error" in result:
        raise ValueError(result["error"])
    return result
