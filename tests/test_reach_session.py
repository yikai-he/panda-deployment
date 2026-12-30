"""Simulated ROS graph only. No robot, camera, sockets or authorization."""
import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from panda_deployment.lab_tasks import HOME_TASKS, DYNAMIC_TASKS
from scripts import lab_session as session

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
    message = {"duplicate": "action_preview expected publisher .*got 2",
               "subscriber": "action_preview expected subscriber .*got 0"}.get(reason)
    with pytest.raises(RuntimeError, match=message):
        session.check_start(g, s, SENDER, "controller", age)


@pytest.mark.parametrize("changed", [False, True])
@pytest.mark.parametrize("task", HOME_TASKS)
@pytest.mark.parametrize("gap", ["lost", "burst", "expired", "auto_burst", "arm_loss", "auto_expired", "arm_decision", "arm_expired",
                               "arm_boundary", "arm_boundary_wrong", "arm_boundary_stale", "arm_boundary_loss"])
def test_policy_waits_without_local_grant(monkeypatch, tmp_path, changed, task, gap):
    configure_grip(monkeypatch)
    monkeypatch.setattr(session, "ROOT", tmp_path)
    monkeypatch.setenv("ROS_STATE_DIR", str(tmp_path))
    monkeypatch.setenv("REACH_POLICY_PYTHON", "/example/python")
    (tmp_path / session.STATE_FILE).touch()
    monkeypatch.setattr(session.reader, "read_snapshot", lambda d: {"reader_status": "receiving"})
    monkeypatch.setattr(session, "graph", lambda ros: ([], [], []))
    snap = dict(session_id="reader", controller_state=state())
    snap["controller_state"].update(start_policy=session.LAB_POLICY_IDS[task], timestamp_ns=123)
    if task in DYNAMIC_TASKS:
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
    if gap.startswith("arm_"):
        events = iter(["initial", "setup_ready", "armed"])

    def snapshot(*args):
        if gap.startswith("arm_boundary") and args[1:] == ("armed",):
            if gap == "arm_boundary_wrong":
                armed["controller_state"]["task_start_sequence"] += 1
            return armed
        event = next(events)
        if event == "initial":
            return snap
        if event == "armed":
            if gap.startswith("arm_boundary"):
                if gap == "arm_boundary_stale":
                    now[0] += 1
                armed["controller_state"].update(task_start_sequence=42, task_steps=0)
                with next(tmp_path.glob("outputs/*/frames.jsonl")).open("a") as out:
                    print(json.dumps(dict(scheduler="arm_transition", task_start_sequence=42)), file=out)
                    if gap == "arm_boundary_loss":
                        print(json.dumps(dict(scheduler="unaligned")), file=out)
            elif gap == "arm_expired":
                now[0] += 1
            elif gap.startswith("arm_"):
                with next(tmp_path.glob("outputs/*/frames.jsonl")).open("a") as out:
                    if gap == "arm_loss":
                        print(json.dumps(dict(scheduler="unaligned")), file=out)
                    print(json.dumps(dict(scheduler="tracking", policy={"action": [1]})), file=out)
            return armed
        now[0] += 200
        with next(tmp_path.glob("outputs/*/frames.jsonl")).open("a") as out:
            stamp = session.time.monotonic_ns()
            if event == "lost" and gap in ("burst", "auto_burst"):
                print(json.dumps(dict(scheduler="lost")), file=out)
                event = "setup_ready"
            elif event == "lost" and gap in ("expired", "auto_expired"):
                event = "setup_ready"
                stamp -= 200_000_001
            print(json.dumps(dict(scheduler=event, acquisition_monotonic_ns=stamp)), file=out)
        return snap

    monkeypatch.setattr(session.reader, "fresh_controller_snapshot", snapshot)
    ros = Mock()
    ros.is_shutdown.return_value = False
    once, manual = Mock(), Mock()
    once.get_num_connections.return_value = int(gap.startswith(("auto_", "arm_boundary")))
    manual.get_num_connections.return_value = 1
    ros.Publisher.side_effect = lambda topic, *a, **kw: once if topic == session.ready_topic(task) + "_once" else manual
    ros.Subscriber.return_value.get_num_connections.return_value = 1
    def launch(cmd, **kwargs):
        assert cmd[3:6] == ["policy", "--task", task]
        assert f"experts/{task}/best.pt" in cmd
        output = session.Path(cmd[-1])
        output.mkdir(parents=True)
        (output / "setup.json").write_text(json.dumps(dict(setup_valid=True, task=task,
            goal_source="auto", goal_base_m=[.5, 0., .18],
            placement=dict(in_training_range=not changed, goal_in_target_workspace=True, issues=[], message="test"))))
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
    if not changed and gap.startswith("arm_boundary_"):
        with pytest.raises(RuntimeError, match="grant changed|without fresh READY|cancelled"):
            session.policy(ros, str, task)
        send.assert_not_called()
        return
    if gap.startswith("auto_") or (gap in ("arm_loss", "arm_expired") and not changed):
        with pytest.raises(RuntimeError, match="cancelled|withdrawn"):
            session.policy(ros, str, task)
        send.assert_not_called()
        grant.assert_not_called()
        once.unregister.assert_called_once()
        return
    if changed:
        with pytest.raises(RuntimeError, match="session changed"):
            session.policy(ros, str, task)
        send.assert_not_called()
    else:
        session.policy(ros, str, task)
        send.assert_called_once()
        if gap == "arm_boundary":
            assert next(send.call_args.kwargs["rows"]) is None
            assert once.publish.call_count == manual.publish.call_count == 1
        if gap == "arm_decision":
            assert next(send.call_args.kwargs["rows"]) == {"action": [1]}
    grant.assert_not_called()
    if gap.startswith(("arm_", "auto_")):
        return
    assert now[0] == 600
    assert manual.publish.call_count == (3 if gap == "burst" else 2)
    once.publish.assert_called_once_with("controller 123")
    once.unregister.assert_called_once()
    assert ros.Publisher.call_args[0][0] == session.ready_topic(task)


@pytest.mark.parametrize("exit_code,reason", [(None, "Robot session lost"), (7, "Policy exited before setup .*code 7")])
def test_setup_failure_never_creates_sender(monkeypatch, tmp_path, exit_code, reason):
    monkeypatch.setattr(session, "ROOT", tmp_path)
    monkeypatch.setenv("ROS_STATE_DIR", str(tmp_path))
    monkeypatch.setenv("REACH_POLICY_PYTHON", "/example/python")
    (tmp_path / session.STATE_FILE).touch()
    monkeypatch.setattr(session.reader, "read_snapshot", lambda d: {"reader_status": "receiving"})
    initial = dict(session_id="reader", controller_state=state())
    changed = dict(session_id="reader", controller_state=dict(state(), session_id="replacement"))
    monkeypatch.setattr(session.reader, "fresh_controller_snapshot", Mock(side_effect=[initial, changed]))
    child = Mock()
    child.poll.return_value = exit_code
    monkeypatch.setattr(session.subprocess, "Popen", Mock(return_value=child))
    ros = Mock()
    ros.is_shutdown.return_value = False
    with pytest.raises(RuntimeError, match=reason):
        session.policy(ros, str)
    ros.Publisher.assert_called_once_with(session.ready_topic("reach") + "_once", str, queue_size=1)
    ros.Publisher.return_value.publish.assert_not_called()
    ros.Publisher.return_value.unregister.assert_called_once()
    assert child.send_signal.call_count == int(exit_code is None)


@pytest.mark.parametrize("failure", ["publisher", "model", "reader"])
def test_shutdown_failure_still_cleans_up_owned_processes(monkeypatch, tmp_path, failure):
    monkeypatch.setenv("ROS_STATE_DIR", str(tmp_path))
    monkeypatch.setenv("REACH_POLICY_PYTHON", "/example/python")
    monkeypatch.setattr(session, "ROOT", tmp_path)
    ros, owned, model, summary = Mock(), Mock(), Mock(), Mock()
    owned.poll.return_value = model.poll.return_value = None
    monkeypatch.setattr(session.subprocess, "Popen", Mock(side_effect=[owned, model]))
    monkeypatch.setattr(session, "_wait_for_idle", Mock(return_value={}))
    monkeypatch.setattr(session, "_wait_for_setup", Mock(side_effect=RuntimeError("setup failed")))
    monkeypatch.setattr(session, "print_summary", summary)
    operations = {"publisher": ros.Publisher.return_value.unregister,
                  "model": model.send_signal, "reader": owned.send_signal}
    operations[failure].side_effect = RuntimeError(failure)
    with pytest.raises(RuntimeError, match=failure):
        session.policy(ros, str)
    for operation in operations.values():
        operation.assert_called_once()
    ros.Subscriber.return_value.unregister.assert_called_once()
    summary.assert_called_once()


def test_window_review_leaves_external_reader_running(monkeypatch, tmp_path):
    configure_grip(monkeypatch)
    monkeypatch.setenv("ROS_STATE_DIR", str(tmp_path))
    monkeypatch.setenv("REACH_POLICY_PYTHON", "/example/python")
    (tmp_path / session.STATE_FILE).touch()
    monkeypatch.setattr(session.reader, "read_snapshot", lambda d: {"reader_status": "receiving"})
    monkeypatch.setattr(session, "_wait_for_idle", Mock(return_value={}))
    ros, launch, review = Mock(), Mock(), Mock()
    monkeypatch.setattr(session.subprocess, "Popen", launch)
    monkeypatch.setattr(session.subprocess, "run", review)
    session.policy(ros, str, "window_open", review=True)
    assert review.call_args.args[0][2] == "scripts/window_review.py"
    launch.assert_not_called()
    ros.Publisher.assert_not_called()
    ros.Subscriber.return_value.unregister.assert_called_once()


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
        session.run(Mock(), str, "window_close")
    configure_grip(monkeypatch)
    lab_tasks.DYNAMIC_TOOL["robotiq_force"] = 11
    with pytest.raises(ValueError):
        session.run(Mock(), str, "window_close")


@pytest.mark.parametrize("case", [
    "extra_action_sender", "missing_action_subscriber", "ready_changed", "duplicate_state", "transient_fault",
    "queued", "real_gap", "stale_queue", "combined", "combined_preview", "child_exit", "start", "preview", "late_policy", "late_ready", "late_preview", "late_stop", "old_policy", "fault", "stop", "controller_changed",
    "stale", "delayed", "lost", "cancel", "sender_changed", "latched", "wrong_session", "shutdown",
])
@pytest.mark.parametrize("task", HOME_TASKS)
def test_wait_one_session(monkeypatch, tmp_path, case, task):
    configure_grip(monkeypatch)
    monkeypatch.setattr(session, "XYZ_SOCKET", tmp_path / "fake.sock")
    monkeypatch.setattr(session.sys.stdin, "isatty", lambda: True)
    monkeypatch.setattr(session.os, "tcgetpgrp", lambda fd: session.os.getpgrp())
    channel = Mock()
    socket = Mock()
    socket.return_value.__enter__ = Mock(return_value=channel)
    socket.return_value.__exit__ = Mock(return_value=False)
    monkeypatch.setattr(session.socket, "socket", socket)
    callbacks = {}
    sender = f"/{task}_policy_123"
    ros = Mock()
    tick = [0]
    controller = None
    if case in ("combined", "combined_preview", "child_exit", "late_policy", "late_stop"):
        controller = Mock()
        controller.poll.side_effect = lambda: 1 if case == "child_exit" and tick[0] == 2 else None
        session.XYZ_SOCKET.touch()
    ros.is_shutdown.side_effect = lambda: case == "shutdown" and tick[0] >= 2
    def clock():
        if tick[0] >= 2 and case in ("queued", "real_gap", "stale_queue"):
            return .06 + (.16 if case == "real_gap" else .12)
        return tick[0] * .06
    monkeypatch.setattr(session.time, "monotonic", clock)
    monkeypatch.setattr(session.time, "time_ns", lambda: tick[0] * 60_000_000)
    monkeypatch.setattr(session.time, "monotonic_ns", lambda: tick[0] * 60_000_000)

    # Each tick publishes fresh controller feedback. Delay either the policy
    # itself or its first READY beyond the former 60-second cutoff.
    policy_tick = 1050 if case in ("late_policy", "late_preview", "late_stop") else 1 + int(controller is not None)
    ready_tick = 1050 if case == "late_ready" else policy_tick

    def publish():
        t = tick[0]
        s = state()
        s.update(start_policy=session.LAB_POLICY_IDS[task], timestamp_ns=session.time.time_ns())
        s["measurement"]["gripper_width_m"] = .08 if task in DYNAMIC_TASKS else 0.
        if t >= 2:
            if case == "controller_changed":
                s["session_id"] = "other"
            if case in ("fault", "stop"):
                s["controller_status"] = "fault" if case == "fault" else "stopped"
            if case == "late_stop" and t == 1040:
                s["controller_status"] = "stopped"
            if case == "stale":
                s["timestamp_ns"] -= 150_000_000
        if case == "transient_fault" and t == 2:
            # A healthy update in the same poll must not hide a preceding fault.
            callbacks[session.HARDWARE_STATE_TOPIC](SimpleNamespace(
                data=json.dumps(dict(payload=dict(s, fault_reason="fault"))),
                _connection_header=dict(callerid=session.CONTROLLER)))
        callbacks[session.HARDWARE_STATE_TOPIC](SimpleNamespace(
            data=json.dumps(dict(payload=s)), _connection_header=dict(callerid=session.CONTROLLER)))
        if controller and not t:
            s["start_policy"] = None
            callbacks[session.HARDWARE_STATE_TOPIC](SimpleNamespace(
                data=json.dumps(dict(payload=s)), _connection_header=dict(callerid=session.CONTROLLER)))
        if t >= ready_tick and not (case == "lost" and t > 1):
            callbacks[session.ready_topic(task) + "_once"](SimpleNamespace(
                data=(case if case in ("cancel", "wrong_session") else
                      "controller " + str(999999999 if case == "delayed" else session.time.time_ns())),
                _connection_header=dict(callerid=sender, latching="1" if case == "latched" else "0")))

    def subscribe(topic, kind, callback, **kwargs):
        callbacks[topic] = callback
        if topic == session.ready_topic(task) + "_once":
            publish()
        return Mock()

    def advance(_):
        tick[0] += 1
        assert tick[0] <= 1053
        publish()

    def topology(_):
        if tick[0] == 2 and case in ("queued", "stale_queue"):
            delay = .04 if case == "queued" else .101
            monkeypatch.setattr(session.time, "monotonic", lambda: clock() + delay)
        pubs = [(session.HARDWARE_STATE_TOPIC, [session.CONTROLLER])]
        if case == "old_policy" or tick[0] >= policy_tick:
            name = sender + "other" if case == "sender_changed" and tick[0] >= 2 else sender
            pubs += [(t, [name]) for t in (session.ready_topic(task) + "_once", session.ready_topic(task),
                                           session.ACTION_PREVIEW_TOPIC)]
        subs = [(session.ACTION_PREVIEW_TOPIC, [session.CONTROLLER])]
        if tick[0] == 3:  # Change the graph on the very poll that would grant.
            if case == "extra_action_sender":
                dict(pubs)[session.ACTION_PREVIEW_TOPIC].append("/other")
            if case == "missing_action_subscriber":
                subs.clear()
            if case == "ready_changed":
                dict(pubs)[session.ready_topic(task)][:] = ["/other"]
            if case == "duplicate_state":
                dict(pubs)[session.HARDWARE_STATE_TOPIC].append("/other")
        return pubs, subs, []

    ros.Subscriber.side_effect = subscribe
    monkeypatch.setattr(session, "graph", topology)
    monkeypatch.setattr(session.time, "sleep", advance)
    if case in ("late_policy", "late_ready", "late_preview"):
        session.run_once(ros, str, task, preview=case == "late_preview", controller=controller)
        assert tick[0] == 1052
        if case == "late_preview":
            socket.assert_not_called()
        else:
            channel.send.assert_called_once()
        return
    if case == "queued":
        session.run_once(ros, str, task, preview=False)
        channel.send.assert_called_once()
        assert tick[0] == 2
        return
    if case in ("combined", "combined_preview"):
        session.run_once(ros, str, task, preview=case == "combined_preview", controller=controller)
        if case == "combined_preview":
            socket.assert_not_called()
            channel.send.assert_not_called()
        else:
            channel.send.assert_called_once()
        assert tick[0] == 4
        return
    if case in ("start", "preview"):
        session.run_once(ros, str, task, preview=case == "preview")
        assert tick[0] == 3
        if case == "start":
            speed = 20 if task in DYNAMIC_TASKS else 255
            channel.send.assert_called_once_with(f"180000000 200 {speed} 5".encode())
            return
        socket.assert_not_called()
    else:
        with pytest.raises(RuntimeError):
            session.run_once(ros, str, task, preview=False, controller=controller)
    if case == "late_stop":
        assert tick[0] == 1040
    channel.send.assert_not_called()


@pytest.mark.parametrize("task", HOME_TASKS)
def test_wait_cli_is_explicit(tmp_path, task):
    import shutil
    import subprocess
    scripts = tmp_path / "scripts"
    scripts.mkdir()
    shutil.copy(session.ROOT / "scripts/lab", scripts)
    (scripts / "lab_startup_common.sh").write_text("load_opti_ros() { true; }\nlab_error() { exit 2; }\n")
    (scripts / "lab_session.py").write_text("import sys; print(*sys.argv[1:])")
    cmd = [scripts / "lab", task, "run"]
    assert subprocess.check_output(cmd + ["--preview-ready"]).strip() == f"preview_ready {task}".encode()
    assert subprocess.check_output(cmd + ["--reviewed-home"]).strip() == f"run {task}".encode()
    flags = ["--reviewed-home", "--when-ready"]
    assert subprocess.check_output(cmd + flags).strip() == f"run_when_ready {task}".encode()
    for args in (cmd + ["--when-ready"], cmd + flags + flags, [scripts / "lab", "unknown", "run"] + flags):
        assert subprocess.run(args).returncode != 0


@pytest.mark.parametrize("task,width,legacy", [
    ("button", 0., "panda-button-lab-v3-sim-jaw90"),
    ("window_close", .08, "panda-window-close-lab-v3-sim"),
])
def test_new_expert_requires_correct_controller_and_endpoint(task, width, legacy):
    s = state()
    s["measurement"]["gripper_width_m"] = width
    s["start_policy"] = legacy
    assert not session.idle(s, task)
    s["start_policy"] = session.LAB_POLICY_IDS[task]
    assert session.idle(s, task)
    s["measurement"]["gripper_width_m"] = .08 - width
    assert not session.idle(s, task)

@pytest.mark.parametrize("task", HOME_TASKS)
def test_auto_requires_freshly_initialized_goal_and_valid_placement(task):
    data = dict(task=task, setup_valid=True, goal_source="auto", goal_base_m=[.5, 0, .18],
                placement=dict(in_training_range=True, goal_in_target_workspace=True, issues=[]))
    assert session.auto_eligible(task, data)
    for change in (dict(setup_valid=False), dict(goal_source="reference"), dict(task="other"),
                   dict(goal_base_m=None), dict(goal_base_m=[float("nan"), 0, 0])):
        assert not session.auto_eligible(task, {**data, **change})
    if task not in ("reach", "hammer"):
        assert not session.auto_eligible(task, dict(data, placement={}))
        outside = dict(data["placement"], in_training_range=False, issues=["bad"])
        assert session.auto_eligible(task, dict(data, placement=dict(outside, issues=[])))
        assert not session.auto_eligible(task, dict(data, placement=dict(outside, issues=[], in_training_range="false")))
        if task == "button":
            for invalid in (dict(outside, goal_in_target_workspace=False), dict(in_training_range=False),
                            dict(goal_in_target_workspace=True), dict(outside, in_training_range="false")):
                assert not session.auto_eligible(task, dict(data, placement=invalid))
        elif task in session.WINDOW_TASKS:
            assert not session.auto_eligible(task, dict(data, placement=outside))

@pytest.mark.parametrize("event", ["grant", "ctrl_c", "disconnect", "old_policy"])
@pytest.mark.parametrize("preview", [False, True])
def test_foreground_controller_lifetime(monkeypatch, tmp_path, event, preview):
    ros, process = Mock(), Mock()
    process.poll.return_value = None
    process.wait.side_effect = lambda: setattr(process.poll, "return_value", 0) or 0
    monkeypatch.setitem(session.sys.modules, "rospy", ros)
    monkeypatch.setitem(session.sys.modules, "std_msgs.msg", SimpleNamespace(String=str))
    monkeypatch.setattr(session, "XYZ_SOCKET", tmp_path / "fake.sock")
    pubs = [(session.ready_topic("reach") + "_once", ["old"])] if event == "old_policy" else []
    monkeypatch.setattr(session, "graph", lambda _: (pubs, [], []))
    spawn = Mock(return_value=process)
    monkeypatch.setattr(session.subprocess, "Popen", spawn)
    run = Mock(side_effect={"ctrl_c": KeyboardInterrupt, "disconnect": RuntimeError}.get(event))
    monkeypatch.setattr(session, "run_once", run)
    if event == "grant":
        assert session.launch_when_ready(["roslaunch"], "reach", preview=preview) == 0
        process.send_signal.assert_not_called()
    else:
        with pytest.raises(KeyboardInterrupt if event == "ctrl_c" else RuntimeError):
            session.launch_when_ready(["roslaunch"], "reach", preview=preview)
        if event == "old_policy":
            spawn.assert_not_called()
            run.assert_not_called()
            return
        process.send_signal.assert_called_once_with(session.signal.SIGINT)
    process.wait.assert_called_once()
    run.assert_called_once_with(ros, str, "reach", preview=preview, controller=process)
    ros.signal_shutdown.assert_called_once()


def test_controller_cli_explicit_combined_mode(tmp_path):
    import shutil
    import subprocess
    scripts = tmp_path / "scripts"
    scripts.mkdir()
    shutil.copy(session.ROOT / "scripts/lab", scripts)
    (scripts / "lab_startup_common.sh").write_text("load_opti_ros() { export PANDA_ROBOT_ADDRESS=mock; }\n")
    (scripts / "lab_task.py").write_text("import sys; print(*sys.argv[1:])")
    flags = ["--reviewed-home", "--confirm-fci-and-collision-settings"]
    cmd = [scripts / "lab", "window_open", "controller", *flags]
    for extra in ([], ["--when-ready"], ["--preview-ready"], ["--auto-init"], ["--auto-init", "--when-ready"]):
        assert subprocess.check_output(cmd + extra, text=True).split() == [
            "controller", "--task", "window_open", "--start", *flags, *[x for x in extra if x != "--auto-init"]]
    for extra in (["--preview-ready", "--when-ready"], ["--when-ready", "--preview-ready"],
                  ["--when-ready", "--when-ready"], ["--auto-init", "--when-ready", "--when-ready"]):
        assert subprocess.run(cmd + extra).returncode != 0


def test_trial_storage(tmp_path, monkeypatch):
    from panda_deployment.experiment_log import update_csv
    monkeypatch.setattr(session, "ROOT", tmp_path)
    root = tmp_path / "outputs"
    assert session.policy_output("reach").parent == root
    review = session.policy_output("window_close", review=True)
    assert review.parent == root and review.name.startswith("window_review_")
    with pytest.raises(ValueError, match="Review requires"):
        session.policy_output("reach", review=True)
    with pytest.raises(ValueError, match="Review requires"):
        session.policy_output("window_open", "trial", review=True)
    for name in ("", ".", "..", "/tmp", "a/b", "a b", "a" * 81):
        with pytest.raises(ValueError):
            session.policy_output("reach", name)
    folder = root / "trials/reach/Expert_01"
    for i in range(2):
        run = session.policy_output("reach", "Expert_01")
        assert run.parent == folder
        run.mkdir(parents=True)
        update_csv(run, {"run_id": str(i)}, {"episode_success": True})
    assert len(list(folder.glob("reach_real_*"))) == 2
    assert len((folder / "summary.csv").read_text().splitlines()) == 3
    assert not (root / "summary.csv").exists()
    assert session.policy_output("reach", "Expert_02").parent != folder
    (folder.parent / "linked").symlink_to(tmp_path)
    with pytest.raises(ValueError):
        session.policy_output("reach", "linked")


def test_trial_cli(tmp_path):
    import shutil
    import subprocess
    scripts = tmp_path / "scripts"
    scripts.mkdir()
    shutil.copy(session.ROOT / "scripts/lab", scripts)
    (scripts / "lab_startup_common.sh").write_text(
        "load_lab_config() { ROS_STATE_TOPIC=/panda_hardware/state; ROS_SETUP=/dev/null; }\n"
        "prepare_state_directory() { true; }\n")
    (scripts / "lab_session.py").write_text("import sys; print(*sys.argv[1:])")
    cmd = [scripts / "lab", "reach", "policy"]
    assert subprocess.check_output(cmd).strip() == b"policy reach"
    assert subprocess.check_output(cmd + ["--trial", "E1"]).strip() == b"policy reach --trial E1"
    assert subprocess.check_output([scripts / "lab", "window_open", "review"]).strip() == b"review window_open"
    for malformed in (["policy --trial E1"], ["review", "--trial", "E1"], ["run --reviewed-home"]):
        assert subprocess.run([scripts / "lab", "window_open", *malformed]).returncode == 2
    for args in (["--trial"], ["--trial", ""], ["--trial", "E1", "extra"]):
        assert subprocess.run(cmd + args).returncode != 0

@pytest.mark.parametrize("count", [0, 1, 2])
def test_action_connection_error_reports_observed_topic_and_count(count):
    pub, sub = Mock(), Mock()
    pub.get_num_connections.return_value = 1
    sub.resolved_name = "/panda_hardware/result"
    sub.get_num_connections.return_value = count
    issue = session.reader.connection_issue([pub, sub])
    if count == 1:
        assert issue is None
    else:
        assert sub.resolved_name in issue and f"got {count}" in issue
    sub.get_num_connections.assert_called_once()
