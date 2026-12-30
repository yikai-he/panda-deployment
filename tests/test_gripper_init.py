from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from scripts import panda_gripper_init as init


def driver(monkeypatch, states, owner=False):
    ros = Mock()
    ros.resolve_name.side_effect = lambda name: name
    graph = [(init.gripper.ROBOTIQ_OUTPUT, ["/other"])] if owner else []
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
    with pytest.raises(RuntimeError, match="timed out"):
        init.run(ros, NS, NS, True)
    ros.Publisher.return_value.publish.assert_called_once()


def test_closed_status_is_read_only(monkeypatch, capsys):
    ros = driver(monkeypatch, [dict(gACT=1, gSTA=3, gGTO=1, gOBJ=3, gPR=255, gPO=254)])
    assert init.run(ros, NS, NS, False) == 0
    assert "ready_closed" in capsys.readouterr().out
    ros.Publisher.assert_not_called()


@pytest.mark.parametrize("task", ["reach", "button", "window_open", "window_close", "push_cuboid", "hammer"])
def test_endpoint_preflight_never_commands_gripper(monkeypatch, task):
    opened = dict(gACT=1, gSTA=3, gGTO=1, gOBJ=3, gPR=0, gPO=3)
    closed = dict(opened, gPR=255, gPO=255)
    monkeypatch.setattr("panda_deployment.gripper._closed_gpo", None)
    for feedback in (opened, closed, dict(opened, gGTO=0), dict(opened, gOBJ=2), {}):
        ros = driver(monkeypatch, [feedback])
        if feedback == (closed if task in ("reach", "button") else opened):
            assert init.run(ros, NS, NS, False, task) == 0
        else:
            with pytest.raises(RuntimeError, match="No command sent"):
                init.run(ros, NS, NS, False, task)
        ros.Publisher.assert_not_called()


OPEN = dict(gACT=1, gSTA=3, gGTO=1, gOBJ=3, gPR=0, gPO=3)
NEAR = dict(OPEN, gPR=2)
MID = dict(OPEN, gGTO=0, gOBJ=0, gPR=174, gPO=154, gCU=0)
CLOSED = dict(OPEN, gPR=255, gPO=228)
ACTIVATED = dict(OPEN, gGTO=0, gOBJ=0)


@pytest.fixture
def prepared_site(monkeypatch):
    monkeypatch.setattr("panda_deployment.gripper._closed_gpo", 228)
    monkeypatch.setattr(init, "load_lab_controller", Mock())
    monkeypatch.setattr(init, "session_grip", lambda task: (42, 5))
    monkeypatch.setattr(init.sys.stdin, "isatty", lambda: True)


@pytest.mark.parametrize("task", ["reach", "push_cuboid", "window_open", "window_close", "button", "hammer"])
def test_prepare_skips_correct_endpoint(monkeypatch, prepared_site, task):
    ros = driver(monkeypatch, [CLOSED if task in ("reach", "button") else OPEN] * 3)
    assert init.prepare(ros, NS, NS, task) == 0
    ros.Publisher.assert_not_called()


@pytest.mark.parametrize("task,old,new,answer", [
    ("reach", OPEN, CLOSED, "close"),
    ("push_cuboid", CLOSED, OPEN, "open"),
    ("window_open", ACTIVATED, OPEN, "open"), ("window_close", ACTIVATED, OPEN, "open"),
    ("button", OPEN, CLOSED, "close"),
    ("hammer", CLOSED, OPEN, "open"),
])
@pytest.mark.parametrize("automatic", [False, True])
def test_prepare_single_move(monkeypatch, prepared_site, task, old, new, answer, automatic, capsys):
    confirm = Mock(return_value=answer)
    monkeypatch.setattr("builtins.input", confirm)
    ros = driver(monkeypatch, [old] * 7 + [new] * 4)
    assert init.prepare(ros, NS, NS, task, automatic=automatic) == 0
    assert confirm.call_count == int(not automatic)
    if automatic:
        output = capsys.readouterr().out
        assert f"Will {answer}" in output and output.isascii()
    ros.Publisher.return_value.publish.assert_called_once_with(
        NS(rACT=1, rGTO=1, rATR=0, rPR=new["gPR"], rSP=42, rFR=5))


@pytest.mark.parametrize("automatic", [False, True])
def test_prepare_reset_activates_then_confirms_open(monkeypatch, prepared_site, automatic, capsys):
    confirm = Mock(return_value="open")
    monkeypatch.setattr("builtins.input", confirm)
    ros = driver(monkeypatch, [{}] * 8 + [dict(gACT=1, gSTA=1)] + [ACTIVATED] * 5 + [OPEN] * 4)
    assert init.prepare(ros, NS, NS, "hammer", automatic=automatic) == 0
    assert confirm.call_count == int(not automatic)
    if automatic:
        assert "activate with full gripper travel" in capsys.readouterr().out
    assert [c.args[0].rGTO for c in ros.Publisher.return_value.publish.call_args_list] == [0, 1]


@pytest.mark.parametrize("bad", [dict(OPEN, gOBJ=i) for i in range(3)] + [
    dict(CLOSED, gPO=229), dict(OPEN, gFLT=5), dict(ACTIVATED, gPO=120),
    dict(ACTIVATED, gOBJ=2), dict(gACT=1, gSTA=1)])
def test_prepare_refuses_uncertain_feedback(monkeypatch, prepared_site, bad):
    ros = driver(monkeypatch, [bad])
    with pytest.raises(RuntimeError):
        init.prepare(ros, NS, NS, "reach")
    ros.Publisher.assert_not_called()


@pytest.mark.parametrize("answer,count", [("", 3), ("close", 3), ("close", 6)])
def test_prepare_abort_or_contact_before_publish(monkeypatch, prepared_site, answer, count):
    monkeypatch.setattr("builtins.input", lambda _: answer)
    ros = driver(monkeypatch, [OPEN] * count + [dict(OPEN, gOBJ=1)])
    with pytest.raises(RuntimeError):
        init.prepare(ros, NS, NS, "reach")
    ros.Publisher.return_value.publish.assert_not_called()


def test_prepare_blocks_another_owner(monkeypatch, prepared_site):
    ros = driver(monkeypatch, [], owner=True)
    with pytest.raises(RuntimeError, match="another publisher"):
        init.prepare(ros, NS, NS, "reach")
    ros.Publisher.assert_not_called()


def test_contact_after_submit_only_requests_stop(monkeypatch, prepared_site):
    monkeypatch.setattr("builtins.input", lambda _: "close")
    ros = driver(monkeypatch, [OPEN] * 7 + [dict(CLOSED, gOBJ=2, gPO=90)])
    with pytest.raises(RuntimeError, match="contact"):
        init.prepare(ros, NS, NS, "reach")
    assert [c.args[0].rGTO for c in ros.Publisher.return_value.publish.call_args_list] == [1, 0]


def test_missing_geometry_blocks_before_ros(monkeypatch):
    monkeypatch.setattr(init, "load_lab_controller", Mock(side_effect=ValueError("geometry")))
    ros = Mock()
    with pytest.raises(ValueError, match="geometry"):
        init.prepare(ros, NS, NS, "push_cuboid")
    assert not ros.mock_calls


def test_prepare_refuses_running_controller(monkeypatch, prepared_site):
    ros = driver(monkeypatch, [])
    ros.get_master.return_value.getSystemState.return_value = (
        1, "", [[(init.HARDWARE_STATE_TOPIC, ["/active"])], [], []])
    with pytest.raises(RuntimeError, match="previous controller"):
        init.prepare(ros, NS, NS, "reach")
    ros.Publisher.assert_not_called()


def test_near_open_is_not_confirmed(monkeypatch, prepared_site):
    ros = driver(monkeypatch, [NEAR] * 3)
    with pytest.raises(RuntimeError, match="near_open"):
        init.run(ros, NS, NS, False, "button")
    with pytest.raises(RuntimeError, match="near_open"):
        init.stable_endpoint(ros, NS)
    with pytest.raises(RuntimeError, match="near_open"):
        init.prepare(ros, NS, NS, "hammer")
    ros.Publisher.assert_not_called()


@pytest.mark.parametrize("states,answer", [
    ([NEAR] * 3, ""),
    ([NEAR] * 3 + [dict(NEAR, gPR=1)] * 3, "open"),
    ([NEAR] * 6 + [dict(NEAR, gPR=3)], "open"),
    *[([dict(NEAR, **change)], "open") for change in (
        dict(gPR=4), dict(gCU=1), dict(gOBJ=2), dict(gPO=4), dict(gFLT=5))],
])
def test_button_near_open_blocks_unsafe_submission(monkeypatch, prepared_site, states, answer):
    monkeypatch.setattr("builtins.input", lambda _: answer)
    ros = driver(monkeypatch, states)
    with pytest.raises(RuntimeError):
        init.prepare(ros, NS, NS, "button")
    ros.Publisher.return_value.publish.assert_not_called()


def test_button_near_open_refuses_motion(monkeypatch, prepared_site):
    monkeypatch.setattr("builtins.input", lambda _: "open")
    ros = driver(monkeypatch, [NEAR] * 7 + [OPEN, NEAR])
    with pytest.raises(RuntimeError, match="near_open"):
        init.prepare(ros, NS, NS, "button")
    ros.Publisher.return_value.publish.assert_not_called()

@pytest.mark.parametrize("states,answer", [
    ([MID] * 3, ""),
    ([MID] * 3 + [dict(MID, gPO=155)] * 3, "open"),
    ([MID] * 6 + [dict(MID, gPR=173)], "open"),
    *[([dict(MID, **change)], "open") for change in (
        dict(gGTO=1), dict(gCU=1), dict(gOBJ=2), dict(gPO=228), dict(gFLT=5))],
])
def test_intermediate_recovery_requires_stability_and_confirmation(monkeypatch, prepared_site, states, answer):
    monkeypatch.setattr("builtins.input", lambda _: answer)
    ros = driver(monkeypatch, states)
    with pytest.raises(RuntimeError):
        init.prepare(ros, NS, NS, "button")
    ros.Publisher.return_value.publish.assert_not_called()


def test_intermediate_is_not_an_endpoint(monkeypatch, prepared_site):
    ros = driver(monkeypatch, [MID] * 3)
    with pytest.raises(RuntimeError, match="active_not_open"):
        init.run(ros, NS, NS, False, "button")
    with pytest.raises(RuntimeError, match="active_not_open"):
        init.stable_endpoint(ros, NS)
    with pytest.raises(RuntimeError, match="active_not_open"):
        init.prepare(ros, NS, NS, "hammer")
    ros.Publisher.assert_not_called()


ARRIVED = dict(OPEN, gPR=85, gPO=85, gCU=0)


@pytest.mark.parametrize("task", ["reach", "button", "push_cuboid", "window_open", "window_close", "hammer"])
@pytest.mark.parametrize("automatic", [False, True])
def test_prepare_from_completed_policy_position(monkeypatch, prepared_site, task, automatic):
    target = CLOSED if task in ("reach", "button") else OPEN
    prompt = Mock(return_value="close" if target is CLOSED else "open")
    monkeypatch.setattr("builtins.input", prompt)
    ros = driver(monkeypatch, [ARRIVED] * 7 + [target] * 4)
    assert init.prepare(ros, NS, NS, task, automatic=automatic) == 0
    assert prompt.call_count == int(not automatic)
    ros.Publisher.return_value.publish.assert_called_once_with(
        NS(rACT=1, rGTO=1, rATR=0, rPR=target["gPR"], rSP=42, rFR=5))


@pytest.mark.parametrize("change", [
    dict(gOBJ=0), dict(gOBJ=1), dict(gOBJ=2), dict(gFLT=5), dict(gCU=1),
    dict(gGTO=0), dict(gPR=86), dict(gPO=86), dict(gPR=86, gPO=86),
    dict(gPR=225, gPO=225), dict(gPR=3, gPO=3),
])
@pytest.mark.parametrize("prior", [0, 2, 6])
def test_no_intermediate_move_after_invalid_or_changed_feedback(monkeypatch, prepared_site, change, prior):
    ros = driver(monkeypatch, [ARRIVED] * prior + [dict(ARRIVED, **change), ARRIVED])
    with pytest.raises(RuntimeError):
        init.prepare(ros, NS, NS, "window_open", automatic=True)
    ros.Publisher.return_value.publish.assert_not_called()


def test_completed_policy_position_cannot_confirm_home(monkeypatch, prepared_site):
    ros = driver(monkeypatch, [ARRIVED])
    with pytest.raises(RuntimeError, match="active_not_open"):
        init.stable_endpoint(ros, NS)
    ros.Publisher.assert_not_called()


@pytest.mark.parametrize("task", ["reach", "button", "hammer", "push_cuboid", "window_open", "window_close"])
def test_ma_cycle_even_if_already_open(monkeypatch, task):
    ros = driver(monkeypatch, [])
    monkeypatch.setattr(init.sys.stdin, "isatty", lambda: True)
    monkeypatch.setattr(init.time, "sleep", Mock())
    opened = ("open", 3)
    monkeypatch.setattr(init, "stable_endpoint", Mock(side_effect=[opened, opened, ("reset", 3), opened]))
    monkeypatch.setattr(init, "run", Mock(return_value=0))
    monkeypatch.setattr(init, "prepare", Mock(return_value=0))
    assert init.initialize_after_home(ros, NS, NS, task) == 0
    pub = ros.Publisher.return_value
    assert [vars(c.args[0]) for c in pub.publish.call_args_list] == [
        *[dict(rACT=0) for _ in range(11)], dict(rACT=1, rGTO=1, rATR=0, rPR=0, rSP=255, rFR=5)]
    assert [c.args[0] for c in init.time.sleep.call_args_list] == [.05]*11 + [.5, .5]
    init.run.assert_called_once_with(ros, NS, NS, False, wait_open=True)
    if task in ("reach", "button"):
        init.prepare.assert_called_once_with(ros, NS, NS, task, automatic=True)
    else:
        init.prepare.assert_not_called()
    pub.unregister.assert_called_once()


def test_no_activation_without_reset_feedback(monkeypatch):
    ros = driver(monkeypatch, [])
    monkeypatch.setattr(init.sys.stdin, "isatty", lambda: True)
    monkeypatch.setattr(init.time, "sleep", Mock())
    monkeypatch.setattr(init, "stable_endpoint", Mock(return_value=("open", 3)))
    with pytest.raises(RuntimeError, match="reset not confirmed"):
        init.initialize_after_home(ros, NS, NS, "reach")
    assert [c.args[0].rACT for c in ros.Publisher.return_value.publish.call_args_list] == [0]*11


@pytest.mark.parametrize("fault", [dict(gFLT=80), dict(gOBJ=2), None])
def test_wait_open_requires_confirmed_feedback(monkeypatch, fault):
    final = dict(gACT=1, gSTA=3, gGTO=1, gPR=0, gPO=3, gOBJ=3)
    ros = driver(monkeypatch, [{}, dict(gACT=1, gSTA=1), dict(final, **(fault or {}))])
    if fault:
        with pytest.raises(RuntimeError, match="Unexpected gripper"):
            init.run(ros, NS, NS, False, wait_open=True)
    else:
        assert init.run(ros, NS, NS, False, wait_open=True) == 0
    ros.Publisher.assert_not_called()
