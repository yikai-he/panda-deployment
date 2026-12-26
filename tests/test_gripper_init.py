from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from scripts import panda_gripper_init as init


def driver(monkeypatch, states, owner=False):
    ros = Mock()
    ros.resolve_name.side_effect = lambda name: name
    graph = [(init.hc.ROBOTIQ_OUTPUT, ["/other"])] if owner else []
    ros.get_master.return_value.getSystemState.return_value = (1, "", [graph, [], []])
    sub, pub = ros.Subscriber.return_value, ros.Publisher.return_value
    sub.get_num_connections.return_value = pub.get_num_connections.return_value = 1
    ros.is_shutdown.return_value = False
    messages = iter(states)
    def advance(_):
        incoming = next(messages)
        msg = dict(gACT=0, gSTA=0, gFLT=0, gPR=0, gPO=0, gGTO=0, gOBJ=0, gCU=0)
        ros.Subscriber.call_args[0][2](NS(**dict(msg, **incoming)))
    monkeypatch.setattr(init.time, "sleep", advance)
    return ros


@pytest.mark.parametrize("activate", [True, False])
def test_raw_fault_blocks(monkeypatch, activate, capsys):
    ros = driver(monkeypatch, [dict(gFLT=80)])
    if activate:
        with pytest.raises(RuntimeError, match="fault_byte_nonzero"):
            init.run(ros, NS, NS, True)
    else:
        assert init.run(ros, NS, NS, False) == 1
    assert "0x50" in capsys.readouterr().out
    ros.Publisher.assert_not_called()


def test_clean_activation(monkeypatch):
    ros = driver(monkeypatch, [{}, {}, dict(gACT=1,gSTA=1), dict(gACT=1,gSTA=3)])
    assert init.run(ros, NS, NS, True) == 0
    ros.Publisher.return_value.publish.assert_called_once_with(NS(rACT=1,rGTO=0,rATR=0,rPR=0,rSP=0,rFR=0))


def test_no_reactivation(monkeypatch):
    ros = driver(monkeypatch, [dict(gACT=1,gSTA=3)])
    assert init.run(ros, NS, NS, True) == 0
    ros.Publisher.assert_not_called()


def test_exclusive(monkeypatch):
    ros = driver(monkeypatch, [{}], owner=True)
    with pytest.raises(RuntimeError, match="another publisher"):
        init.run(ros, NS, NS, True)
    ros.Publisher.assert_not_called()


def test_activation_finishes_before_fingers_reopen(monkeypatch):
    ros = driver(monkeypatch, [{}, {}, dict(gACT=1, gSTA=1, gPO=229),
                               dict(gACT=1, gSTA=3, gPO=222, gCU=29),
                               dict(gACT=1, gSTA=3, gPO=3)])
    assert init.run(ros, NS, NS, True) == 0
    ros.Publisher.return_value.publish.assert_called_once()


def test_reopening_fault_still_aborts(monkeypatch):
    ros = driver(monkeypatch, [{}, {}, dict(gACT=1, gSTA=3, gPO=222), dict(gFLT=80)])
    with pytest.raises(RuntimeError, match="fault_byte_nonzero"):
        init.run(ros, NS, NS, True)
    ros.Publisher.return_value.publish.assert_called_once()


def test_reopening_does_not_extend_timeout(monkeypatch):
    from itertools import chain, repeat
    ros = driver(monkeypatch, chain([{}, {}], repeat(dict(gACT=1, gSTA=3, gPO=222))))
    ticks = iter(range(50))
    monkeypatch.setattr(init.time, "monotonic", lambda: next(ticks))
    with pytest.raises(RuntimeError, match="超时"):
        init.run(ros, NS, NS, True)
    ros.Publisher.return_value.publish.assert_called_once()


def test_closed_status_is_read_only(monkeypatch, capsys):
    ros = driver(monkeypatch, [dict(gACT=1, gSTA=3, gGTO=1, gOBJ=3, gPR=255, gPO=254)])
    assert init.run(ros, NS, NS, False) == 0
    assert "ready_closed" in capsys.readouterr().out
    ros.Publisher.assert_not_called()


@pytest.mark.parametrize("task", ["reach", "button", "window_close", "push_cuboid", "hammer"])
def test_endpoint_preflight_never_commands_gripper(monkeypatch, task):
    opened = dict(gACT=1, gSTA=3, gGTO=1, gOBJ=3, gPR=0, gPO=3)
    closed = dict(opened, gPR=255, gPO=255)
    monkeypatch.setattr("panda_deployment.gripper._closed_gpo", None)
    for feedback in (opened, closed, dict(opened, gGTO=0), dict(opened, gOBJ=2), {}):
        ros = driver(monkeypatch, [feedback])
        if feedback == (closed if task == "reach" else opened):
            assert init.run(ros, NS, NS, False, task) == 0
        else:
            with pytest.raises(RuntimeError, match="No command sent"):
                init.run(ros, NS, NS, False, task)
        ros.Publisher.assert_not_called()
