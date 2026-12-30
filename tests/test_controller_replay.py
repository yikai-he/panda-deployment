"""Golden traces from 1d31638. Fake ROS, device and clock. Only diagnostics may use a worker."""
import json
import logging
import math
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from panda_deployment import franky_motion as fm
from panda_deployment.control_protocol import within_ttl
from scripts import panda_hardware_controller as hc

from helpers.hardware import Clock
from helpers.replay import replay, summaries


def scenarios():
    for task in (hc.PUSH_TASK, hc.REACH_TASK):
        for bias in (0, 1, 3, 5, 10):
            for case in ("forward", "reverse", "zero", "correct"):
                # Zero bias makes the corrective action identical to zero.
                if bias or case != "correct":
                    yield task, bias, case
        yield task, 0, "alternate"
    for case in ("blocked", "lag"):
        yield hc.PUSH_TASK, 0, case
    for case in ("overwrite", "reject", "contact", "collision", "reflex", "errors", "submit", "poll",
                 "join", "confirmation", "stop", "early", "final_timeout", "deadline", "watchdog",
                 "grip_loss", "grip_fault", "disconnect", "gap", "stale", "regress"):
        yield hc.REACH_TASK, 0, case


def expected_trace(task, bias, case):
    baseline = json.loads(Path(__file__).with_name("controller_1d31638.json").read_text())
    expected = baseline[f"{task}/{bias}/{case}"]
    # Keep the original archive intact. Only four Reach traces used distance rejection.
    if task == hc.REACH_TASK and expected[4] in (
            "target_step_limit", "initial EE gap plus requested translation exceeds the step limit"):
        if case == "reject":
            expected = [2, 0, 2, None, None, "fault", "motion_supervision_failed",
                        "3da1d6e8253ebbc4ce7dabfdd70ab5cc203599643bad397ef8b867615eadb371"]
        else:
            digest = {
                (5, "forward"): "70126b102404698dc46a16aa6b131869b7575167c5e1404b515e31504a8d95a0",
                (10, "forward"): "40cec458d1815c6262bec8f8e98467d485962834e5efcb710799e4c4108d930d",
                (10, "zero"): "64d45c49746b59d0a735e3cb22b593ddbdfe277d091fcad040afda83ea268e0e",
            }[bias, case]
            expected = [200, 0, 2 if case == "zero" else 200, None, None, "disarmed", "task_step_limit", digest]
    return expected


# One isolated replay per input. Check every applicable diagnostic on that run.
FAILURES = {
    "join": ("motion_supervision_failed", "controlled_stop_failed"),
    "confirmation": ("motion_supervision_failed", "controlled_stop_state_failed"),
    "workspace": ("task_action_rejected", None),
    "reject": ("motion_supervision_failed", None),
    "submit": ("backend_apply_failed", None),
    "poll": ("sdk_motion_error", "controlled_stop_not_stationary"),
    "gap": ("tracking_error_limit", None),
    "final_timeout": ("motion_completion_timeout", None),
    "overwrite": (None, None),
    "grip_fault": ("robotiq_feedback_unavailable", None),
}
CATEGORIES = {
    "workspace": "target_validation_failure",
    "gap": "tracking_error",
    "contact": "hardware_fault",
    "submit": "hardware_fault",
    "confirmation": "hardware_fault",
    "final_timeout": "motion_timeout",
    "watchdog": "task_failure",
    "overwrite": "normal_completion",
    "stop": "controlled_stop",
}


def assert_reach_diagnostics(case, trace, row):
    if case in FAILURES:
        assert_summary(case, trace, row, *FAILURES[case])
    if case in CATEGORIES:
        assert_reach_outcome(case, row, CATEGORIES[case])
    if case in ("forward", "zero", "final_timeout", "stop", "confirmation", "watchdog"):
        assert_lifecycle(case, row)
    if case in ("forward", "stop", "confirmation", "join"):
        assert_feedback(case, row)


@pytest.mark.parametrize("task,bias,case", list(scenarios()))
def test_controller_trace(tmp_path, monkeypatch, task, bias, case):
    rows = summaries(monkeypatch)
    trace = replay(tmp_path, monkeypatch, task, bias, case)
    assert trace == expected_trace(task, bias, case)
    if bias == 0 and case == "zero":
        assert trace == expected_trace(task, bias, "correct")
    if task == hc.REACH_TASK and bias == 0:
        row, = rows
        assert_reach_diagnostics(case, trace, row)
    if task == hc.REACH_TASK and bias == 5 and case == "forward":
        row, = rows
        assert row["accepted_action_count"] == 200 and row["rejected_action_count"] == 0
        assert row["termination_category"] == "normal_completion"
        assert row["submission_tcp_base_m"] is not None
        assert row["translation_budget_m"] is row["remaining_translation_budget_m"] is None
        assert row["action_state_age_ms"] is not None


def test_reach_workspace_rejection(tmp_path, monkeypatch):
    # This case was added after the frozen baseline.
    rows = summaries(monkeypatch)
    trace = replay(tmp_path, monkeypatch, hc.REACH_TASK, 0, "workspace")
    row, = rows
    assert_reach_diagnostics("workspace", trace, row)


def assert_summary(case, trace, row, primary, secondary):
    accepted, rejected, moves, _, reason, status, _, _ = trace
    assert row["primary_failure_code"] == primary
    assert row["secondary_failure_reason"] == secondary
    assert row["final_controller_state"] == status
    assert row["authorized_step_count"] == 6
    assert row["accepted_action_count"] == accepted
    assert row["rejected_action_count"] == rejected
    assert row["arm_submission_count"] == moves - int(case == "submit")
    assert row["rejection_reason"] == reason
    assert row["approved_dynamics"] is True
    assert row["configured_max_acceleration_m_s2"] == 0.025
    assert row["actual_ee_speed_m_s"] == 0
    assert row["action_age_ms"] is None
    if secondary:
        assert row["stop_confirmed"] is False
    if case in ("join", "confirmation"):
        assert row["primary_failure_reason"] == "robot reported cartesian_contact"
        assert row["cartesian_contact"][0] == 1
    if case == "workspace":
        assert row["active_target_ee_position"] != row["requested_target_ee_position"]
        assert row["rejection_reason"] == "target_outside_workspace"
    if case == "reject":
        assert accepted == moves == 2 and rejected == 0
        assert row["termination_category"] == "active_target_error"
        assert row["active_target_distance_m"] == pytest.approx(.1)
    if case in ("submit", "poll"):
        assert "fake " + case in row["sdk_exception"]
    if case == "final_timeout":
        assert row["remaining_finalization_deadline_s"] <= 0 < row["remaining_motion_deadline_s"]
    if case == "grip_fault":
        assert row["gripper_fault"] == 14


def assert_reach_outcome(case, row, category):
    assert row["termination_category"] == category
    req = row["reach_request"]
    assert req["task_goal_distance_m"] == pytest.approx(
        math.dist(req["execution_tcp_world_m"], [0, .85, .20]))
    assert req["commanded_sample_interval_s"] > 0
    assert row["authorized_envelope"]["translation_budget_m"] is None
    if case == "workspace":
        assert row["primary_failure_code"] == "task_action_rejected"
        assert row["final_controller_state"] == "fault"
        assert row["last_accepted_sequence"] < req["sequence"]
        assert row["last_accepted_target_world_m"] != req["adapted_target_world_m"]
        assert row["active_target_ee_position"] == req["active_before_ee_base_m"]
        assert row["action_event_counts"] == {category: 1}
    if case == "confirmation":
        assert row["stop_confirmed"] is False
        assert row["secondary_failure_reason"] == "controlled_stop_state_failed"
    if case == "overwrite":
        assert row["submitted_dynamics_factors"] == row["relative_dynamics_factor"]
        assert row["termination_reason"] == "task_step_limit"


def assert_lifecycle(case, row):
    life = row["reach_lifecycle"]
    normal = case in ("forward", "zero")
    exhausted = normal or case == "final_timeout"
    assert life["steps_exhausted"] is exhausted
    assert life["finite_finalization_started"] is exhausted
    assert life["normal_step_limit_end"] is normal
    assert life["task_success"] is None
    if exhausted:
        assert life["final_budget_s"] == 2
        assert life["final_motion_submitted"] is (case != "zero")
        assert life["final_sdk_joined_before_stop"] is (None if case == "zero" else normal)
        assert life["final_idle_before_stop"] is normal
    else:
        assert life["final_budget_s"] is life["final_idle_before_stop"] is None
    if normal or case == "stop":
        assert life["idle_geometry"]["distance_m"] > .05
        assert life["idle_geometry"]["inside_radius"] is False
    if case == "confirmation":
        assert life["idle_geometry"] is None
    if case == "final_timeout":
        assert life["final_timeout_phase"] == "await_motion"
        assert row["primary_failure_code"] == "motion_completion_timeout"


def assert_feedback(case, row):
    if case == "stop":
        assert row["stop_confirmed"] is True
        assert row["stop_feedback"]["peak_excursion_m"] is None
    else:
        assert row["stop_feedback"] is None
    if case == "forward":
        assert row["response_intervals"] == row["accepted_action_count"] - 1
        assert row["mean_response"]["interval_ms"] > 0
        assert row["mean_response"]["measured_m"] == pytest.approx(.0002)


@pytest.mark.parametrize("offset", [-1, 0, 1])
@pytest.mark.parametrize("measured,target", [
    ((0, 0, 0), (1, 0, 0)), ((1, 0, 0), (1, 0, 0)), ((1, 0, 0), (-1, 0, 0)),
    ((1, 0, 0), (0, 1, 0)), ((1, 0, 0), (0, 0, 0)), ((1, 2, 0), (2, 1, 0)),
])
def test_exact_budget(offset, measured, target):
    commanded = (0, 0, 0)
    cost = math.hypot(*target) + math.dist(measured, commanded)
    limit = float(np.nextafter(cost, math.inf if offset > 0 else 0)) if offset else cost
    limits = NS(translation_budget_m=limit, contains=lambda point: True)
    if offset < 0:
        with pytest.raises(ValueError, match="initial EE gap"):
            fm.check_translation(measured, commanded, target, limits, allow_zero=True)
    else:
        fm.check_translation(measured, commanded, target, limits, allow_zero=True)


def test_time_boundaries(monkeypatch):
    from scripts import ros_state_reader
    clock = Clock()
    monkeypatch.setattr(ros_state_reader, "time", clock)
    monkeypatch.setattr(fm, "time", clock)
    policy = dict(execution_mode="inference_only", action_valid=True, action_ready_monotonic_ns=clock.ns)
    limits = NS(state_age_ns=100_000_000)
    first = NS(host_observed_monotonic_ns=clock.ns, robot_time_ms=5, estimated_cartesian_velocity_base=None)
    clock.sleep(0.1)
    fm.check_sample_timing(first, None, limits)
    clock.ns += 1
    with pytest.raises(RuntimeError, match="stale"):
        fm.check_sample_timing(first, None, limits)
    clock.ns += 149_999_999
    assert ros_state_reader.valid_policy(policy, max_age_ns=250_000_000)
    clock.ns += 1
    assert not ros_state_reader.valid_policy(policy, max_age_ns=250_000_000)


def test_diagnostic_failure_is_inert(tmp_path, monkeypatch):
    logger = logging.getLogger("rosout.panda_hardware")
    original = logger.log

    def broken(level, fmt, *args, **kwargs):
        if fmt == "Panda episode %s":
            raise OSError("fake logging failure")
        original(level, fmt, *args, **kwargs)

    monkeypatch.setattr(logger, "log", broken)
    trace = replay(tmp_path, monkeypatch, hc.REACH_TASK, 0, "reject")
    assert trace == expected_trace(hc.REACH_TASK, 0, "reject")


def test_push_overwrite_matches_only_latest(tmp_path, monkeypatch):
    # Both traces contain six ticks. The overwritten opposite action must never accumulate.
    with monkeypatch.context() as patch:
        latest = replay(tmp_path, patch, hc.PUSH_TASK, 0, "latest")
    assert replay(tmp_path, monkeypatch, hc.PUSH_TASK, 0, "overwrite") == latest


def test_protocol_ttl_edges():
    assert not within_ttl(99, 100, 10)
    assert within_ttl(100, 100, 10)
    assert within_ttl(109, 100, 10)
    assert not within_ttl(110, 100, 10)


@pytest.mark.parametrize("flags,expected", [
    ((False, False, False, False), "local"),
    ((True, False, False, False), "state-only"),
    ((True, True, False, False), "preview"),
    ((True, True, True, False), "action-xyz"),
    ((True, True, True, True), "action-task"),
])
def test_execution_mode(flags, expected):
    assert hc.execution_mode(*flags).value == expected


@pytest.mark.parametrize("case", ["two_episodes", "fault_retry", "first_invalid"])
def test_reach_lifecycle(tmp_path, monkeypatch, case):
    rows = summaries(monkeypatch)
    accepted, refused, _, _, _, state, reason, _ = replay(tmp_path, monkeypatch, hc.REACH_TASK, 0, case)
    if case == "two_episodes":
        assert (accepted, refused, state, reason) == (7, 0, "disarmed", "task_step_limit")
        first, second = rows
        assert first["controller_session_id"] == second["controller_session_id"]
        assert first["episode_id"] != second["episode_id"]
        assert second["last_accepted_sequence"] > first["last_accepted_sequence"]
        assert second["accepted_action_count"] == 1
        assert second["warning_summary"]["duplicate_or_out_of_order"]["recovered"]
    elif case == "fault_retry":
        assert (accepted, refused, state, reason) == (2, 0, "fault", "motion_supervision_failed")
        assert len(rows) == 1 and rows[0]["severity"] == "FAULT"
    else:
        assert (accepted, refused, state, reason) == (0, 1, "fault", None)
        row, = rows
        assert row["severity"] == "ERROR" and row["final_controller_state"] == state
        assert row["termination_reason"] == "task_action_rejected"
