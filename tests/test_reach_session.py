"""Simulated ROS graph only. No robot, camera, sockets or authorization."""
import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from panda_deployment.lab_tasks import HOME_TASKS, DYNAMIC_TASKS
from scripts import reach_session as session

SENDER = "/reach_policy_123"


def state():
    return dict(start_policy=session.LAB_POLICY_IDS["reach"], valid=True, session_id="controller", controller_status="disarmed", fault_reason=None,
                measurement=dict(valid=True, robot_mode="Idle", gripper_width_m=0.))


def graph():
    return ([(session.READY, [SENDER]), (session.ACTION_PREVIEW_TOPIC, [SENDER]),
             (session.HARDWARE_STATE_TOPIC, [session.CONTROLLER])],
            [(session.ACTION_PREVIEW_TOPIC, [session.CONTROLLER])], [])


def test_run_uses_one_local_grant_only(monkeypatch):
    ros = Mock()
    monkeypatch.setattr(session, "graph", lambda ros: graph())
    call = Mock()
    monkeypatch.setattr(session.subprocess, "run", call)
    s = state()
    s.update(timestamp_ns=session.time.time_ns())
    ros.wait_for_message.side_effect = [
        SimpleNamespace(data="controller", _connection_header={"callerid": SENDER}),
        SimpleNamespace(data=json.dumps({"payload": s}))]
    session.run(ros, str)
    call.assert_called_once()
    assert call.call_args[0][0][-4:] == ["--authorize-task", "200", "255", "5"]


@pytest.mark.parametrize("reason", ["moving", "session", "stale", "future", "fault", "gripper",
                                    "unknown", "duplicate", "subscriber", "invalid"])
def test_refuse_start(reason):
    s, g, age = state(), graph(), .01
    if reason == "moving":
        s["measurement"]["robot_mode"] = "Move"
    if reason == "session":
        s["session_id"] = "other"
    if reason == "stale":
        age = .101
    if reason == "future":
        age = -.01
    if reason == "fault":
        s["fault_reason"] = "fault"
    if reason == "gripper":
        s["measurement"]["gripper_width_m"] = .01
    if reason == "unknown":
        g[0].pop(0)
    if reason == "duplicate":
        g[0][1][1].append("/another")
    if reason == "subscriber":
        g[1].clear()
    if reason == "invalid":
        s["valid"] = False
    with pytest.raises(RuntimeError):
        session.check_start(g, s, SENDER, "controller", age)


@pytest.mark.parametrize("changed", [False, True])
@pytest.mark.parametrize("task", HOME_TASKS)
def test_policy_waits_without_local_grant(monkeypatch, tmp_path, changed, task):
    configure_grip(monkeypatch)
    monkeypatch.setattr(session, "ROOT", tmp_path)
    monkeypatch.setenv("ROS_STATE_DIR", str(tmp_path))
    monkeypatch.setenv("REACH_POLICY_PYTHON", "/example/python")
    (tmp_path / session.STATE_FILE).touch()
    monkeypatch.setattr(session.reader, "read_snapshot", lambda d: {"reader_status": "receiving"})
    monkeypatch.setattr(session, "graph", lambda ros: ([], [], []))
    snap = dict(session_id="reader", controller_state=state())
    snap["controller_state"].update(start_policy=session.LAB_POLICY_IDS[task])
    if task != "reach":
        snap["controller_state"]["measurement"]["gripper_width_m"] = .08
    armed = dict(session_id="reader", controller_state=dict(snap["controller_state"], controller_status="armed"))
    if changed:
        armed["controller_state"]["session_id"] = "other"
    # Fast-forward ten minutes while continuing to receive fresh observations.
    now = [0]
    monkeypatch.setattr(session.time, "monotonic", lambda: now[0])
    monkeypatch.setattr(session.time, "monotonic_ns", lambda: now[0] * 10**9)
    monkeypatch.setattr(session.time, "sleep", lambda _: None)
    events = iter(["initial", "setup_ready", "lost", "setup_ready", "armed"])

    def snapshot(*args):
        event = next(events)
        if event == "initial":
            return snap
        if event == "armed":
            return armed
        now[0] += 200
        with next(tmp_path.glob("outputs/*/frames.jsonl")).open("a") as out:
            print(json.dumps(dict(scheduler=event, acquisition_monotonic_ns=session.time.monotonic_ns())), file=out)
        return snap

    monkeypatch.setattr(session.reader, "fresh_controller_snapshot", snapshot)
    ros = Mock()
    ros.is_shutdown.return_value = False
    ros.Publisher.return_value.get_num_connections.return_value = 1
    ros.Subscriber.return_value.get_num_connections.return_value = 1
    def launch(cmd, **kwargs):
        assert cmd[3:6] == ["policy", "--task", task]
        assert f"experts/{task}/best.pt" in cmd
        output = session.Path(cmd[-1])
        output.mkdir(parents=True)
        (output / "setup.json").write_text(json.dumps(dict(setup_valid=True, task=task)))
        (output / "frames.jsonl").touch()
        child = Mock()
        child.poll.return_value = None
        child.wait.return_value = 0
        return child
    monkeypatch.setattr(session.subprocess, "Popen", launch)
    grant = Mock()
    monkeypatch.setattr(session.subprocess, "run", grant)
    send = Mock(return_value={"episode_outcome": "horizon"})
    monkeypatch.setattr(session.reader, "send_task_actions", send)
    if changed:
        with pytest.raises(RuntimeError, match="session changed"):
            session.policy(ros, str, task)
        send.assert_not_called()
    else:
        session.policy(ros, str, task)
        send.assert_called_once()
    grant.assert_not_called()
    assert now[0] == 600
    assert ros.Publisher.return_value.publish.call_count == 2
    assert ros.Publisher.call_args[0][0] == session.ready_topic(task)


def test_changed_session_while_collecting_never_creates_sender(monkeypatch, tmp_path):
    monkeypatch.setattr(session, "ROOT", tmp_path)
    monkeypatch.setenv("ROS_STATE_DIR", str(tmp_path))
    monkeypatch.setenv("REACH_POLICY_PYTHON", "/example/python")
    (tmp_path / session.STATE_FILE).touch()
    monkeypatch.setattr(session.reader, "read_snapshot", lambda d: {"reader_status": "receiving"})
    initial = dict(session_id="reader", controller_state=state())
    changed = dict(session_id="reader", controller_state=dict(state(), session_id="replacement"))
    monkeypatch.setattr(session.reader, "fresh_controller_snapshot", Mock(side_effect=[initial, changed]))
    child = Mock()
    child.poll.return_value = None
    monkeypatch.setattr(session.subprocess, "Popen", Mock(return_value=child))
    ros = Mock()
    ros.is_shutdown.return_value = False
    with pytest.raises(RuntimeError, match="Robot session lost"):
        session.policy(ros, str)
    ros.Publisher.assert_not_called()
    child.send_signal.assert_called_once()


def configure_grip(monkeypatch):
    from panda_deployment import lab_tasks
    monkeypatch.setattr(lab_tasks, "DYNAMIC_TOOL", dict(
        robotiq_speed=20, robotiq_force=5, robotiq_max_speed=30, robotiq_max_force=10))


@pytest.mark.parametrize("task", DYNAMIC_TASKS)
def test_dynamic_run_requires_same_task_and_open_feedback(task, monkeypatch):
    configure_grip(monkeypatch)
    topic = session.ready_topic(task)
    sender = f"/{task}_policy_123"
    g = graph()
    g[0][:2] = [(topic, [sender]), (session.ACTION_PREVIEW_TOPIC, [sender])]
    monkeypatch.setattr(session, "graph", lambda ros: g)
    call = Mock()
    monkeypatch.setattr(session.subprocess, "run", call)
    s = state()
    s["measurement"]["gripper_width_m"] = .08
    for other in (None, *DYNAMIC_TASKS):
        if other != task:
            s["start_policy"] = session.LAB_POLICY_IDS.get(other)
            with pytest.raises(RuntimeError):
                session.check_start(g, s, sender, "controller", 0., task)
    s.update(start_policy=session.LAB_POLICY_IDS[task], timestamp_ns=session.time.time_ns())
    ros = Mock()
    ros.wait_for_message.side_effect = [
        SimpleNamespace(data="controller", _connection_header={"callerid": sender}),
        SimpleNamespace(data=json.dumps({"payload": s}))]
    session.run(ros, str, task)
    call.assert_called_once()
    assert call.call_args[0][0][-4:] == ["--authorize-task", "200", "20", "5"]


def test_missing_or_excessive_gripper_settings(monkeypatch):
    from panda_deployment import lab_tasks
    monkeypatch.setattr(lab_tasks, "DYNAMIC_TOOL", {})
    with pytest.raises(ValueError):
        session.run(Mock(), str, "button")
    configure_grip(monkeypatch)
    lab_tasks.DYNAMIC_TOOL["robotiq_force"] = 11
    with pytest.raises(ValueError):
        session.run(Mock(), str, "button")
