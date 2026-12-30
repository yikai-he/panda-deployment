"""Local Unix datagrams for controller task grants and stops."""

import socket
import time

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
    return (len(task) == 3 and task[0] > 0 and all(0 <= value <= 255 for value in task[1:]))


def grant_message(stamp, task):
    return " ".join(map(str, (stamp, *task))).encode("ascii")


def poll_xyz_access(channel, arm, stop, *, grant_after_ns=0):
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
        if arm and len(fields) == 4 and all(field.isdigit() for field in fields):
            stamp, *task = map(int, fields)
            if stamp > grant_after_ns and within_ttl(time.monotonic_ns(), stamp, COMMAND_TTL_NS) and valid_task(task):
                grant = task
    return grant
