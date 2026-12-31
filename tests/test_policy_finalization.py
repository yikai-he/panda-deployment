"""Offline Lab last-window experiment with the existing controller and fake Franky."""
import csv
from dataclasses import replace
from pathlib import Path
from unittest.mock import Mock

import pytest
from panda_deployment import controller as motion_controller, gripper

from offline_experiments.phase6e.episode import decision, outcome, schedule

from helpers.cartesian import frame
from helpers.hardware import Clock
from helpers.replay import summaries
from panda_deployment import franky_motion as fm, franky_readonly
from scripts import panda_hardware_controller as hc

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("case", ["forward", "original_poll", "reverse", "zero", "idle", "manual", "deadline",
                                  "target_limit", "contact", "join_failed", "not_stationary", "grip_failed"])
def test_last_window(case, rig, monkeypatch):
    clock = Clock()
    for module in (hc, fm, franky_readonly, motion_controller, gripper):
        monkeypatch.setattr(module, "time", clock)
    rows = summaries(monkeypatch)
    adapter = hc.load_preview_adapter(ROOT / "configs/policy_reach_lab.example.yaml")
    task = hc.LAB_REACH_TASK
    n = 200 if case == "forward" else 2
    progress = schedule(n)
    limits = replace(rig.limits, workspace_min=(.2,-.5,.1), measured_ee_speed_limit_m_s=.01,
                     target_error_limit_m=.020 if case == "target_limit" else .045,
                     timeout=.25 if case == "deadline" else 60.)
    robot = rig.robot
    robot.active = False
    robot.poll_motion.side_effect = lambda: not robot.active
    def join(*, timeout):
        clock.sleep(timeout if case == "join_failed" else .001)
        return case != "join_failed"
    robot.join_motion.side_effect = join
    def move(motion, *, asynchronous):
        assert asynchronous
        robot.active = motion != "stop"
    robot.move.side_effect = move
    robot.stop.side_effect = lambda: setattr(robot, "active", False)
    def state(_):
        raw = frame(0, angle=0)
        raw.time.to_msec = lambda: clock.ns // 10**6
        raw.robot_mode.name = "Move" if robot.active else "Idle"
        if case == "contact" and progress.completion_due(clock.ns):
            raw.cartesian_contact[0] = 1
        if case == "not_stationary" and robot.join_motion.called:
            raw.dq[0] = .02
        return raw
    type(robot).state = property(state)
    def grip():
        return ("stop_unconfirmed" if case == "grip_failed" else "at_target", 0)
    publish = Mock()
    ctrl = hc.Controller(rig.sdk, robot, limits, publish, stop_gripper=grip)
    ctrl.diagnostics.period_ns = progress.period_ns
    ctrl.diagnostics.geometry_adapter = adapter
    for _ in range(2):
        clock.sleep(.02)
        ctrl.read()
    def feedback():
        ctrl.gripper_sample = dict(host_observed_monotonic_ns=clock.ns, registers=dict(gACT=1, gSTA=3, gFLT=0, gGTO=1, gOBJ=3, gPR=255, gPO=255))
    feedback()
    assert ctrl.arm(policy=task, steps=n) is None
    arm_sequence = ctrl.sequence
    clock.sleep(.02)
    for _ in range(2000):
        feedback()
        ctrl.read()
        ctrl.supervise()
        ctrl.state()
        manual = case == "manual" and not progress.remaining
        event = decision(progress, clock.ns, fault=ctrl.fault_reason, manual_stop=manual)
        if event == "fault":
            break
        if event in ("window_end", "manual_stop"):
            ctrl.stop()
            break
        if event == "submit":
            sign = 0 if case == "idle" else 1
            if progress.remaining == 1 and case in ("zero", "reverse"):
                sign = 0 if case == "zero" else -1
            request = hc.ActionPreview(ctrl.session_id, ctrl.sequence, "b"*32, [sign]*3+[1], True, True, task)
            recent = [(ctrl.sequence, clock.ns, ctrl.measurement)]
            reply, candidate = hc.submit_xyz_action(ctrl, adapter, request, recent, arm_sequence,
                                                    lambda: False)
            assert reply["accepted"], reply
            assert candidate.delta_policy_world_m == pytest.approx((.02*sign,)*3)
            adapter.accept(candidate)
            progress.accept(clock.ns, reply["arm_submitted"])
        remaining = progress.next_ns - clock.ns
        poll = round(hc.POLL_S * 1e9)
        delay = (max(poll//2, min(poll, remaining)) if case == "original_poll"
                 else progress.window_wait_ns(clock.ns, poll))
        assert poll//2 <= delay <= poll
        clock.sleep(delay / 1e9)
    else:
        pytest.fail("unbounded replay")
    row, = rows
    assert row["accepted_action_count"] == n
    lifecycle = row["reach_lifecycle"]
    assert lifecycle["finite_finalization_started"] is False
    assert row["remaining_finalization_deadline_s"] is None
    for key in ("final_timeout_phase", "final_budget_s", "final_motion_submitted",
                "final_sdk_joined_before_stop", "final_idle_before_stop"):
        assert lifecycle[key] is None
    assert all(not c.kwargs["return_when_finished"] for c in rig.sdk.CartesianMotion.call_args_list)
    assert publish.call_count == 1
    if case in ("forward","original_poll","reverse","zero","idle","target_limit","contact","deadline"):
        if case in ("target_limit", "contact"):
            assert ("target_over_limit_m" if case == "target_limit" else "cartesian_contact") in row["warning_summary"]
        assert outcome(event,row) == ("horizon",None)
        assert outcome(event,row,inside=True,blocked=True) == ("horizon",False)
        assert outcome(event,row,inside=True,blocked=False) == ("horizon",True)
        assert outcome(event,row,inside=True) == ("horizon",None)
        assert row["time_since_last_accepted_action_ms"] == (130 if case == "original_poll" else 125)
        if case == "forward":
            assert row["observed_action_acceptance_hz"] == pytest.approx(8.)
        assert rig.sdk.CartesianPoseStopMotion.call_count == int(case != "idle")
        assert row["termination_reason"] == "stop_requested"
        assert row["stop_confirmed"] is True
        assert row["stop_feedback"]["idle_robot_ms"] > row["stop_feedback"]["start_robot_ms"]
        assert outcome(event,dict(row, stop_confirmed=False)) == ("stop_unconfirmed", None)
    elif case == "manual":
        assert outcome(event,row) == ("manual_stop",None)
        assert row["time_since_last_accepted_action_ms"] == 20
    else:
        assert outcome(event,row,inside=True,blocked=False) == ("fault",None)
        if case in ("join_failed", "not_stationary"):
            assert row["stop_confirmed"] is False
        if case == "join_failed":
            robot.stop.assert_called_once()
        assert row["primary_failure_code"] == dict(join_failed="controlled_stop_failed",
            not_stationary="controlled_stop_not_stationary",grip_failed="robotiq_stop_unconfirmed")[case]


def test_exact_boundary_and_priority():
    p = schedule(1)
    p.accept(1, True)
    def check(now, fault=None, manual=False):
        return decision(p, now, fault=fault, manual_stop=manual)
    assert check(125000000) == "wait"
    assert check(125000001) == "window_end"
    assert check(125000001, manual=True) == "manual_stop"
    assert check(125000001, "contact", True) == "fault"


def test_planner_comparison():
    def read(name):
        with (ROOT / "offline_experiments" / name).open() as f:
            return list(csv.DictReader(f))
    prior = {r["profile"]:r for r in read("phase6d/termination.csv") if r["branch"]=="tick_then_stop"}
    rows = read("phase6e/window.csv")
    assert len(rows) == 27
    for r in rows:
        assert float(r["net_mm"]) == float(r["at_switch_mm"])
        if r["sign"] == "1" and r["window_ms"] == "125":
            baseline = prior[r["profile"]]
            assert float(r["net_mm"]) == pytest.approx(float(baseline["net_along_diagonal_mm"]),abs=1e-5)
            assert float(r["stop_ms"])+125 == pytest.approx(float(baseline["duration_ms"]),abs=.0001)


def test_step_cap_commits_only_on_acceptance_and_never_extends():
    progress = schedule(200)
    assert progress.limit_for(3) == 3
    assert progress.remaining == 200
    assert progress.accept(10, True, stop_step=3) == (None, None)
    assert progress.accept(20, False, stop_step=200) == (10, None)
    assert (progress.accepted, progress.remaining) == (2, 1)
    with pytest.raises(ValueError, match="No authorized steps"):
        progress.accept(25, True, stop_step=2)
    assert progress.accept(30, True) == (10, 20)
    assert not progress.completion_due(30 + progress.period_ns - 1)
    assert progress.completion_due(30 + progress.period_ns)
    with pytest.raises(ValueError, match="No authorized steps"):
        progress.accept(40, False)
    assert (progress.accepted, progress.remaining) == (3, 0)
