"""Simulated registration without camera, robot or ROS."""
from collections import deque
from dataclasses import replace
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest

from helpers.hardware import Clock, FakeRos
from helpers.perception import frame, poses, state
from panda_deployment.control_protocol import (ActionPreview, RegistrationHold, MotionResult,
                                               LAB_REACH_TASK, decode, encode)
from panda_deployment.lab_async import StateHistory, Packet
from panda_deployment.lab_tasks import TASKS
from panda_deployment.registration_recovery import RegistrationRecovery, check_continuity
from scripts import ros_state_reader as reader


def scenario(task):
    history = StateHistory(None)
    recovery = RegistrationRecovery()
    clock = Mock()
    clock.decisions.preview.task = task
    clock.start_sequence = 1
    clock.session = None

    def tick(n, ack=None, step=1, delta=0., generation=1, status="moving"):
        now = n * 125_000_000
        row = dict(state(now), status="ok", controller_status=status,
                   task_start_sequence=1, task_steps=step, pause_sequence=ack, controller_sequence=n+1)
        history.add(row)
        clock.session = history.active_session()
        clock.generation = (generation, 1)
        clock.tick.return_value = dict(policy=dict(robot_state=row))
        estimates = poses(task)
        for pose in estimates.values():
            pose.T_frame_object[0, 3] += delta
        packet = Packet(replace(frame(n), acquisition_monotonic_ns=now), estimates, generation, 4, 20)
        return recovery.tick(clock, packet, history, now)

    assert "policy" in tick(1, step=0, status="armed")
    assert "policy" in tick(2)
    recovery.wrap(lambda: None)()
    assert "registration_hold" in tick(3)
    return recovery, tick


@pytest.mark.parametrize("task", TASKS)
def test_barrier(task):
    r, tick = scenario(task)
    for i in range(4, 100):
        assert "registration_hold" in tick(i)
    for i in range(100, 103):
        assert "registration_hold" in tick(i, 100)
    assert tick(103, 100)["policy"]["robot_state"]["pause_sequence"] == 100
    assert "policy" in tick(104, step=2)
    assert r.report(104 * 125_000_000)["recovery_count"] == 1
    assert r.report(104 * 125_000_000)["pause_duration_s"] == 12.625


def test_recovery_rejects_jumps_old_stream_and_camera_loss():
    r, tick = scenario("reach")
    tick(4, 4)
    with pytest.raises(RuntimeError, match="discontinuity"):
        tick(5, 4, delta=.015)
    r.acquisition_stamp = lambda: None
    with pytest.raises(RuntimeError, match="Camera"):
        tick(6, 4)
    r.acquisition_stamp = None
    with pytest.raises(RuntimeError, match="15 s"):
        tick(140, 4)


def test_late_registration_and_generation_change_restart_validation():
    r, tick = scenario("hammer")
    for n in range(4, 7):
        assert "policy" not in tick(n, 4)
    for n in (7, 8):
        assert "policy" not in tick(n, 4, generation=2)
    r.wrap(lambda: None)()
    for n in (9, 10):
        assert "policy" not in tick(n, 4, generation=2)
    assert "policy" in tick(11, 4, generation=2)


def test_sender_heartbeat_beyond_ten_seconds(monkeypatch):
    clock = Clock()
    monkeypatch.setattr(reader, "time", clock)
    initial = dict(session_id="reader", controller_state=dict(
        session_id="session", sequence=3, task_start_sequence=2))
    current = dict(session_id="reader", controller_state=dict(initial["controller_state"]))
    monkeypatch.setattr(reader, "fresh_controller_snapshot", lambda *a: current)
    messages, results = [], deque()

    def rows():
        for i in range(220):
            current["received_monotonic_ns"] = clock.ns
            current["controller_state"]["sequence"] = 4+i
            yield dict(registration_wait=True, reader="reader", controller="session", start=2,
                       task=LAB_REACH_TASK, tick_ns=clock.ns)
        current["controller_state"].update(sequence=230, pause_sequence=10)
        yield dict(sample_ns=clock.ns, source="native_sac", action_ready_monotonic_ns=clock.ns,
                   execution_mode="inference_only", action_valid=True, observation_valid=True,
                   task=LAB_REACH_TASK, stop_step=12, action=[0,0,0,1], robot_state=dict(status="ok",
                   controller_status="moving", controller_sequence=225, pause_sequence=10,
                   reader_session_id="reader", controller_session_id="session"))

    def publish(wire):
        req = decode(wire)
        messages.append(req)
        if isinstance(req, ActionPreview):
            assert req.resume_sequence == 10 and req.stop_step == 12
            results.append(encode(MotionResult("session", 225, clock.time_ns(), "stopped", "task_step_limit")))

    result = reader.send_task_actions(FakeRos(), NS(publish=publish), [], deque(), results,
                                      None, initial, rows=rows())
    assert result["episode_outcome"] == "horizon"
    assert len(messages) == 221 and all(isinstance(m, RegistrationHold) for m in messages[:-1])


def test_gripper_pause_requires_independent_stable_feedback():
    from panda_deployment.gripper import RegistrationGrip, ROBOTIQ_MAX_AGE_NS

    def feedback(t, contact=2, go=1, position=130):
        return dict(host_observed_monotonic_ns=t, registers=dict(
            gGTO=go, gPR=255, gPO=position, gOBJ=contact))

    hold = RegistrationGrip(feedback(2), 255, 1, 2)
    for t in (3, 3, 3, 4):
        assert not hold.observe(feedback(t), t)
    assert hold.observe(feedback(5), 5)
    with pytest.raises(RuntimeError, match="position"):
        hold.observe(feedback(6, position=138), 6)
    with pytest.raises(RuntimeError, match="contact"):
        hold.observe(feedback(7, contact=0), 7)
    moving = RegistrationGrip(feedback(2, contact=0), 255, 1, 2)
    t = 2 + ROBOTIQ_MAX_AGE_NS
    with pytest.raises(RuntimeError, match="stop unconfirmed"):
        moving.observe(feedback(t, contact=0), t)


def test_real_decision_clock_reinfers_from_stopped_sample(monkeypatch):
    from panda_deployment import lab_async

    decisions = Mock()
    decisions.preview = NS(task="reach", source="native_sac", task_id=None)
    decisions.reader.tcp_offset_ee_m = lab_async.CLOSED_OFFSET
    decisions.pads = decisions.episode.terminal = None
    decisions.observe.return_value = dict(action=[0, 0, 0, 1], episode={})
    clock = lab_async.DecisionClock(decisions, task_stream=True)
    recovery = RegistrationRecovery()
    history = StateHistory(None)

    def tick(n, ack=None, steps=1):
        now = n * 125_000_000
        monkeypatch.setattr(lab_async, "time", NS(monotonic_ns=lambda: now))
        history.add(dict(state(now, x=.41 if ack else .4), status="ok",
                         controller_status="moving" if steps else "armed",
                         task_start_sequence=1, task_steps=steps,
                         pause_sequence=ack, controller_sequence=n+1))
        packet = Packet(replace(frame(n), acquisition_monotonic_ns=now),
                        poses("reach"), int(n >= 4), 4, 20)
        return recovery.tick(clock, packet, history, now)

    assert "policy" in tick(1, steps=0)
    assert "policy" in tick(2)
    recovery.wrap(lambda: None)()
    assert "registration_hold" in tick(3)
    for n in range(4, 7):
        assert "registration_hold" in tick(n, ack=5)
    assert decisions.observe.call_count == 2
    assert tick(7, ack=5)["policy"]["robot_state"]["pause_sequence"] == 5
    assert decisions.observe.call_args[0][2]["tcp_base_m"][0] == .41
    assert "policy" in tick(8, steps=2)
    assert recovery.resumed == 1


@pytest.mark.parametrize("limit", [0, -1, 201, True, 2.5, "12"])
def test_invalid_stop_step(limit):
    request = ActionPreview("session", 1, "a"*32, [0,0,0,1], True, True, LAB_REACH_TASK)
    with pytest.raises(ValueError, match="stop step"):
        replace(request, stop_step=limit)
    with pytest.raises(ValueError, match="stop step"):
        replace(request, stop_step=10, task=False, execute_xyz=False)


@pytest.mark.parametrize("task,key", [("reach", "cube"), ("push_cuboid", "cuboid"), ("button", "button_cap")])
def test_only_cube_recovery_accepts_equivalent_half_turn(task, key):
    before = NS(frame=frame(), poses=poses(task))
    after = NS(frame=frame(1), poses=poses(task, 1))
    first = before.poses[key].T_frame_object
    after.poses[key].T_frame_object[:] = first @ np.diag([-1., -1., 1., 1.])
    if key == "cube":
        check_continuity(before, after)
    else:
        with pytest.raises(RuntimeError, match="pose discontinuity"):
            check_continuity(before, after)
