"""Controller datagrams with a deterministic clock and no hardware or ROS."""
from threading import Event
from unittest.mock import Mock

import pytest

from panda_deployment import controller_ipc as ipc
from helpers.hardware import Clock


@pytest.fixture
def clock(monkeypatch):
    clock = Clock()
    monkeypatch.setattr(ipc, "time", clock)
    return clock


def messages(*data):
    channel = Mock()
    channel.recvfrom.side_effect = [(packet, None) for packet in data] + [BlockingIOError()]
    return channel


@pytest.mark.parametrize("task", [[], [200, 0, 255], [1, 255, 0]])
def test_grant_wire_format_and_expiry(clock, task):
    packet = ipc.grant_message(clock.ns, task)
    assert packet.split() == [str(x).encode() for x in [clock.ns, *task]]
    assert ipc.poll_xyz_access(messages(packet), False, Event()) is None
    clock.ns += ipc.COMMAND_TTL_NS - 1
    assert ipc.poll_xyz_access(messages(packet), True, Event()) == task
    clock.ns += 1
    assert ipc.poll_xyz_access(messages(packet), True, Event()) is None


def test_stop_overrides_grant_without_consuming_next_packet(clock):
    packet = ipc.grant_message(clock.ns, [200, 5, 1])
    channel = messages(packet, b"stop", packet)
    stop = Event()
    assert ipc.poll_xyz_access(channel, True, stop) is None
    assert stop.is_set() and channel.recvfrom.call_count == 2


def test_invalid_or_future_grants_are_ignored(clock):
    stamp = str(clock.ns).encode()
    channel = messages(stamp + b" 0 0 0", stamp + b" 1 256 0", stamp + b" 1 0 256",
                       stamp + b" 1 -1 0", stamp + b" 1 0", ipc.grant_message(clock.ns + 1, []))
    assert ipc.poll_xyz_access(channel, True, Event()) is None


def test_unconfigured_reset_replies_without_interrupting_lab_grant(clock):
    import json

    channel = Mock()
    channel.recvfrom.side_effect = [
        (b"preview-reset interactive", "preview"),
        (f"confirm-reset {clock.ns} token".encode(), "confirm"),
        (f"reset {clock.ns} digest".encode(), None),
        (ipc.grant_message(clock.ns, [20, 10, 5]), None),
        BlockingIOError(),
    ]
    stop = Event()
    assert ipc.poll_xyz_access(channel, True, stop, allow_preview=True) == [20, 10, 5]
    assert not stop.is_set()
    assert [(address, json.loads(data)["error"]) for (data, address), _ in channel.sendto.call_args_list] == [
        ("preview", "controller has no reset configuration loaded"),
        ("confirm", "reset preview is no longer available"),
    ]
