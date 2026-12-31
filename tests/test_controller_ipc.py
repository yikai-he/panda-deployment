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


@pytest.mark.parametrize("task", [[200, 0, 255], [1, 255, 0]])
def test_grant_wire_format_and_expiry(clock, task):
    packet = ipc.grant_message("current", clock.ns, task)
    assert packet.split() == [str(x).encode() for x in ["current", clock.ns, *task]]
    assert ipc.poll_xyz_access(messages(packet), None, Event()) is None
    clock.ns += ipc.COMMAND_TTL_NS - 1
    assert ipc.poll_xyz_access(messages(packet), "current", Event()) == task
    clock.ns += 1
    assert ipc.poll_xyz_access(messages(packet), "current", Event()) is None


def test_stop_overrides_grant_without_consuming_next_packet(clock):
    packet = ipc.grant_message("current", clock.ns, [200, 5, 1])
    channel = messages(packet, b"stop", packet)
    stop = Event()
    assert ipc.poll_xyz_access(channel, "current", stop) is None
    assert stop.is_set() and channel.recvfrom.call_count == 2


def test_invalid_or_future_grants_are_ignored(clock):
    stamp = f"current {clock.ns}".encode()
    channel = messages(stamp + b" 0 0 0", stamp + b" 1 256 0", stamp + b" 1 0 256",
                       stamp + b" 1 -1 0", stamp + b" 1 0", ipc.grant_message("current", clock.ns + 1, [1, 0, 0]))
    assert ipc.poll_xyz_access(channel, "current", Event()) is None


def test_old_xyz_and_reset_packets_cannot_authorize_motion(clock):
    stamp = str(clock.ns).encode()
    channel = messages(stamp, stamp + b" 200 255 5", ipc.grant_message("old", clock.ns, [200, 255, 5]), b"preview-reset interactive", b"confirm-reset " + stamp + b" token",
                       b"reset " + stamp + b" digest")
    stop = Event()
    assert ipc.poll_xyz_access(channel, "current", stop) is None
    assert not stop.is_set()
    channel.sendto.assert_not_called()
