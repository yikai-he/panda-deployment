"""Golden traces from 1d31638. Fake ROS, device and clock. Only diagnostics may use a worker."""
import hashlib
import json
import math
import threading
from collections import deque
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest

from position_limits import equal_positions

from panda_deployment import franky_motion as fm, franky_readonly
from scripts import panda_hardware_controller as hc
from test_franky_backend_ros import FakeRobot, FakeRos


class Clock:
    ns = 10**10

    def monotonic_ns(self):
        return self.ns

    def time_ns(self):
        return self.ns + 10**18

    def monotonic(self):
        return self.ns / 1e9

    def sleep(self, seconds):
        self.ns += round(seconds * 1e9)


class Robot(FakeRobot):
    def __init__(self, trace, case):
        super().__init__()
        self.trace, self.case = trace, case
        self.stream = self.hold = True
        self.joint_speed, self.command_velocity = 0.006, 1e-5

    @property
    def state(self):
        raw = super().state
        self.trace.append(("state", self.ms, self.x))
        if self.moves:
            if self.case == "collision":
                raw.joint_collision[2] = 1
            if self.case == "errors":
                raw.current_errors = ["joint_reflex"]
            if self.case == "regress":
                self.ms -= 100
        return raw

    def move(self, motion, **kwargs):
        self.trace.append(("move", motion, kwargs))
        super().move(motion, **kwargs)

    def poll_motion(self):
        self.trace.append("poll")
        if self.target and self.case == "poll":
            self.target = None
            raise RuntimeError("fake poll")
        if self.target and (self.case == "early" or
                            self.finish_flags[-1] and self.case != "final_timeout"):
            self.target = None
        return self.target is None

    def stop(self):
        self.trace.append("stop")
        super().stop()

    def join_motion(self, *, timeout):
        self.trace.append(("join", timeout))
        return self.case != "join"


def replay(tmp_path, monkeypatch, task, bias, case):
    clock, trace, ros = Clock(), [], FakeRos()
    robot = Robot(trace, case)
    robot.commanded_offset = -bias / 1000
    if case == "submit":
        robot.move_error = RuntimeError("fake submit")
    if case == "confirmation":
        robot.stop_settle_speed = 0.01
    for module in (hc, fm, franky_readonly):
        monkeypatch.setattr(module, "time", clock)

    class Event(threading.Event):
        def wait(self, timeout):
            clock.sleep(timeout)

    monkeypatch.setattr(hc, "threading", NS(Event=Event, Lock=threading.Lock))
    monkeypatch.setattr(hc, "uuid", NS(uuid4=lambda: NS(hex="a" * 32)))
    monkeypatch.setattr(hc, "XYZ_SOCKET", tmp_path / "fake.sock")
    socket = Mock()
    monkeypatch.setattr(hc, "socket", socket)
    grants = deque()

    def receive(_):
        if not grants:
            raise BlockingIOError
        return grants.popleft(), None

    socket.socket.return_value.recvfrom.side_effect = receive
    path = tmp_path / "limits.json"
    path.write_text(json.dumps(dict(
        workspace_min_base_m=[0, 0, 0], workspace_max_base_m=[.27 if case == "workspace" else 1, 1, 1],
        position_limits=equal_positions(0.02), existing_uniform_torque_threshold_nm=1, existing_uniform_force_threshold_n=1,
        motion_timeout_s=0.3 if case == "deadline" else 60,
        approved_dynamics=dict(max_speed_m_s=0.010, max_acceleration_m_s2=0.025, max_jerk_m_s3=0.25),
    )))
    limits = fm.Limits.load(path)
    config = "policy_reach_cube_ros_smoke.yaml" if task == hc.REACH_TASK else "policy_push_cube_ros_smoke.yaml"
    adapter = hc.load_preview_adapter(Path(hc.__file__).resolve().parents[1] / "configs" / config)

    def motion(affine, ref, **kwargs):
        trace.append(("motion", affine, ref, kwargs))
        robot.finish_flags.append(kwargs["return_when_finished"])
        return affine[0]

    sdk = NS(Affine=lambda translation, quaternion: (translation, quaternion),
             ReferenceType=NS(Absolute="absolute"), RelativeDynamicsFactor=lambda *args: args,
             CartesianMotion=motion, CartesianPoseStopMotion=lambda: "controlled_stop")
    ros.get_name = lambda: "/fake"
    ros.get_master = lambda: NS(getSystemState=lambda: (1, "", [[], [], []]))
    ros.Publisher(hc.ACTION_PREVIEW_TOPIC, str, 1)
    ros.Publisher(hc.ROBOTIQ_INPUT, NS, 1)
    ros.Subscriber(hc.ROBOTIQ_OUTPUT, NS, lambda m: trace.append(("grip", vars(m.data))), 1)
    steps = 200 if case in ("forward", "reverse", "zero", "correct", "blocked", "lag", "alternate") else 6
    receipts, results, states = [], [], []

    def receipt(msg):
        row = json.loads(msg.data)
        trace.append(("receipt", row))
        receipts.append(row)
        if not row["accepted"]:
            return
        if case in ("forward", "reverse", "alternate", "lag"):
            delta = row["target_ee_position_base_m"][0] - robot.x
            limit = 0.00005 if case == "lag" else 0.0002
            robot.x += max(-limit, min(limit, delta))
        robot.contact = case in ("contact", "join", "confirmation")
        robot.reflex = case == "reflex"
        if case == "disconnect":
            ros.publishers.remove(hc.ACTION_PREVIEW_TOPIC)
        if case == "gap":
            robot.commanded_offset = 0.021
        if case == "stale":
            clock.sleep(0.101)
        if case == "stop":
            grants.append(b"stop")

    old_action = None
    retry_at = None
    replayed_old = False

    def state(msg):
        nonlocal old_action, retry_at, replayed_old
        sample = hc.decode(msg.data)
        status = sample.controller_status
        states.append(status)
        trace.append(("status", status, sample.sequence, sample.fault_reason))
        assert sample.sequence < 2000, case
        if len(states) == 2:
            grants.append(f"{clock.ns} {steps} 20 5".encode())
        if receipts and status in ("fault", "disarmed", "stopped"):
            if case in ("two_episodes", "fault_retry") and retry_at is None:
                retry_at = sample.sequence
                grants.append(f"{clock.ns} 1 20 5".encode())
                ros.subscribers[hc.ACTION_PREVIEW_TOPIC](NS(data=old_action))
            elif case == "fault_retry" and sample.sequence < retry_at + 4:
                assert status == "fault"
            else:
                ros.closed = True
                return
        if not (receipts and case == "grip_loss"):
            fault = 14 if receipts and case == "grip_fault" else 0
            ros.subscribers[hc.ROBOTIQ_INPUT](NS(gACT=1, gGTO=1, gSTA=3, gOBJ=3,
                                                 gFLT=fault, gPR=30, gPO=30, gCU=0))
        if status not in ("armed", "moving") or (receipts and case == "watchdog"):
            return
        if retry_at is not None and case == "two_episodes" and not replayed_old:
            assert status == "armed" and len(results) == 1
            replayed_old = True
            ros.subscribers[hc.ACTION_PREVIEW_TOPIC](NS(data=old_action))
            return
        value = 0.12 if task == hc.REACH_TASK else 0.04
        if case == "reverse" or case == "alternate" and len(receipts) % 2:
            value = -value
        if case == "zero":
            value = 0
        if case == "correct":
            value = max(-1, -bias / (100 if task == hc.REACH_TASK else 5))
        if case == "first_invalid":
            value = 2
        if case == "fault_retry" and receipts:
            value = 1
        if case in ("blocked", "lag"):
            value = 1
        if case in ("reject", "workspace") and receipts:
            value = 1
        for a in ((-1, value) if case == "overwrite" else (value,)):
            request = hc.ActionPreview(sample.session_id, sample.sequence, "b" * 32,
                                       [0, a, 0, (-1) ** len(receipts)], True, True, task)
            if old_action is None:
                old_action = hc.encode(request)
            ros.subscribers[hc.ACTION_PREVIEW_TOPIC](NS(data=hc.encode(request)))

    ros.Subscriber(hc.STATE, str, state, 1)
    ros.Subscriber(hc.ACTION_PREVIEW_RESULT_TOPIC, str, receipt, 1)
    ros.Subscriber(hc.RESULT, str, lambda m: results.append(json.loads(m.data)), 1)
    hc.run_controller(ros, str, object, object, sdk, robot, limits, robotiq_message_type=NS,
                      preview_adapter=adapter, execute_xyz=True, robotiq_output_type=NS)
    rejected = [r for r in receipts if not r["accepted"]]
    accepted = len(receipts) - len(rejected)
    reason = results[-1]["payload"]["reason"] if results else None
    trace.append(results)
    digest = hashlib.sha256(json.dumps(trace, sort_keys=True, allow_nan=False).encode()).hexdigest()
    return [accepted, len(rejected), len(robot.moves), accepted + 1 if rejected else None,
            rejected[0]["rejection_reason"] if rejected else None, states[-1], reason, digest]


def scenarios():
    for task in (hc.PUSH_TASK, hc.REACH_TASK):
        for bias in (0, 1, 3, 5, 10):
            for case in ("forward", "reverse", "zero", "correct"):
                yield task, bias, case
        yield task, 0, "alternate"
    for case in ("blocked", "lag"):
        yield hc.PUSH_TASK, 0, case
    for case in ("overwrite", "reject", "contact", "collision", "reflex", "errors", "submit", "poll",
                 "join", "confirmation", "stop", "early", "final_timeout", "deadline", "watchdog",
                 "grip_loss", "grip_fault", "disconnect", "gap", "stale", "regress"):
        yield hc.REACH_TASK, 0, case


@pytest.mark.parametrize("task,bias,case", scenarios())
def test_controller_trace(tmp_path, monkeypatch, task, bias, case):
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
    assert replay(tmp_path, monkeypatch, task, bias, case) == expected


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


def summaries(monkeypatch):
    rows = []
    logger = hc.logging.getLogger("rosout.panda_hardware")
    original = logger.log

    def capture(level, fmt, *args, **kwargs):
        if fmt == "Panda episode %s":
            rows.append(json.loads(args[0]))
        else:
            original(level, fmt, *args, **kwargs)

    monkeypatch.setattr(logger, "log", capture)
    return rows


@pytest.mark.parametrize("case,primary,secondary", [
    ("join", "motion_supervision_failed", "controlled_stop_failed"),
    ("confirmation", "motion_supervision_failed", "controlled_stop_state_failed"),
    ("workspace", "task_action_rejected", None),
    ("reject", "motion_supervision_failed", None),
    ("submit", "backend_apply_failed", None),
    ("poll", "sdk_motion_error", "controlled_stop_not_stationary"),
    ("gap", "tracking_error_limit", None),
    ("final_timeout", "motion_completion_timeout", None),
    ("overwrite", None, None),
    ("grip_fault", "robotiq_feedback_unavailable", None),
])
def test_summary(tmp_path, monkeypatch, case, primary, secondary):
    rows = summaries(monkeypatch)
    accepted, rejected, moves, _, reason, status, _, _ = replay(tmp_path, monkeypatch, hc.REACH_TASK, 0, case)
    row, = rows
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


def test_diagnostic_failure_is_inert(tmp_path, monkeypatch):
    logger = hc.logging.getLogger("rosout.panda_hardware")
    original = logger.log

    def broken(level, fmt, *args, **kwargs):
        if fmt == "Panda episode %s":
            raise OSError("fake logging failure")
        original(level, fmt, *args, **kwargs)

    monkeypatch.setattr(logger, "log", broken)
    test_controller_trace(tmp_path, monkeypatch, hc.REACH_TASK, 0, "reject")


def test_push_overwrite_matches_only_latest(tmp_path, monkeypatch):
    # Both traces contain six ticks. The overwritten opposite action must never accumulate.
    with monkeypatch.context() as patch:
        latest = replay(tmp_path, patch, hc.PUSH_TASK, 0, "latest")
    assert replay(tmp_path, monkeypatch, hc.PUSH_TASK, 0, "overwrite") == latest


def test_protocol_ttl_edges():
    assert not hc.within_ttl(99, 100, 10)
    assert hc.within_ttl(100, 100, 10)
    assert hc.within_ttl(109, 100, 10)
    assert not hc.within_ttl(110, 100, 10)


@pytest.mark.parametrize("flags,expected", [
    ((False, False, False, False), "local"),
    ((True, False, False, False), "state-only"),
    ((True, True, False, False), "preview"),
    ((True, True, True, False), "action-xyz"),
    ((True, True, True, True), "action-task"),
])
def test_execution_mode(flags, expected):
    assert hc.execution_mode(*flags).value == expected


def test_reach_no_distance_budget_summary(tmp_path, monkeypatch):
    rows = summaries(monkeypatch)
    replay(tmp_path, monkeypatch, hc.REACH_TASK, 5, "forward")
    row, = rows
    assert row["accepted_action_count"] == 200 and row["rejected_action_count"] == 0
    assert row["termination_category"] == "normal_completion"
    assert row["submission_tcp_base_m"] is not None
    assert row["translation_budget_m"] is row["remaining_translation_budget_m"] is None
    assert row["action_state_age_ms"] is not None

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
