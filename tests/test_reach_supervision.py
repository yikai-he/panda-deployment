"""Phase 5A. Pure geometry, recorded samples and the existing fake controller."""
import math
from pathlib import Path
from unittest.mock import Mock

import numpy as np
import pytest

from panda_deployment.diagnostics import EpisodeDiagnostics, position_metrics
from test_controller_configuration import BASE, APPROVED, load
from test_controller_replay import hc, replay, summaries
from test_franky_backend_ros import FakeRobot, reach_submission_fixture


@pytest.mark.parametrize("case,category", [
    ("workspace", "target_validation_failure"),
    ("gap", "tracking_error"),
    ("contact", "hardware_fault"),
    ("submit", "hardware_fault"),
    ("confirmation", "hardware_fault"),
    ("final_timeout", "motion_timeout"),
    ("watchdog", "task_failure"),
    ("overwrite", "normal_completion"),
    ("stop", "controlled_stop"),
])
def test_reach_outcome(tmp_path, monkeypatch, case, category):
    rows = summaries(monkeypatch)
    replay(tmp_path, monkeypatch, hc.REACH_TASK, 0, case)
    row, = rows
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


def test_reach_active_target_excess_keeps_original_stop(tmp_path, monkeypatch):
    rows = summaries(monkeypatch)
    robot = FakeRobot()
    limits = load(tmp_path, dict(BASE, approved_dynamics=APPROVED))
    c = hc.Controller(None, robot, limits, Mock(), stop_gripper=lambda: (None, None))
    c.read()
    c.read()
    assert c.arm(policy=hc.REACH_TASK, steps=3) is None
    c.start = c.sample
    c.status = "moving"
    c.deadline_ns = hc.time.monotonic_ns() + 1_000_000_000
    c.command = hc.RobotCommand(c.session_id, 1, hc.time.time_ns(), hc.COMMAND_TTL_NS,
                                (.28, .125, .5), (0., 0., 0., 1.))
    c.diagnostics.request(1, c.command.target_ee_position_base_m)
    c.diagnostics.accept(hc.time.monotonic_ns(), False)
    c.supervise(policy_task=hc.REACH_TASK)
    row, = rows
    assert c.status == "fault" and c.fault_reason == "motion_supervision_failed"
    assert row["termination_category"] == "active_target_error"
    assert row["primary_failure_reason"] == "measured EE exceeded the motion bounds"
    assert row["active_geometry"]["measured_to_target_ee_m"] == pytest.approx(.03)
    assert row["measured_to_commanded_ee_m"] == 0


def test_reach_expiry_invalid_and_clipping():
    adapter, controller, associated = reach_submission_fixture()
    controller._summary = Mock()
    diag = controller.diagnostics = EpisodeDiagnostics()
    diag.begin("unit", 1, "action-task", hc.REACH_TASK, 5, None)
    controller.status = "armed"
    now = hc.time.monotonic_ns()
    controller.arm_until_ns = now + hc.ARM_WINDOW_NS

    def send(action, stamp):
        req = hc.ActionPreview(controller.session_id, 2, "f"*32, action, True, True, hc.REACH_TASK)
        return hc.submit_xyz_action(controller, adapter, req, [(2, stamp, associated)], 1, lambda: False)

    send((0, 0, 0, 0), now - hc.XYZ_HEARTBEAT_TIMEOUT_NS)
    assert controller.status == "armed" and diag.rejection_category == "expired_action"
    send((2, 0, 0, 0), now)
    assert diag.rejection_category == "invalid_action"
    assert diag.action_events == {"expired_action": 1, "invalid_action": 1}
    controller.submit.assert_not_called()
    controller.status = "armed"
    send((0, 0, -1, 0), now)
    fields = diag.reach_request.fields()
    assert fields["raw_target_world_m"][2] == pytest.approx(.00878079)
    assert fields["rebased_target_world_m"][2] == pytest.approx(.00938079)
    assert fields["adapted_target_world_m"][2] == .019
    assert fields["raw_requested_distance_m"] == .1
    assert fields["requested_target_distance_m"] == pytest.approx(.09038079)
    assert fields["training_clipped"]


def test_missing_goal_and_command_history_are_unknown():
    values = position_metrics((0, 0, 0), (0, 0, 0), None, None, None, (1, 2, 3), None)
    assert values.pop("measured_tracking_error_m") == 0
    assert all(value is None for value in values.values())


@pytest.mark.parametrize("scene", [16, 51, 96])
def test_phase4c_geometry(scene):
    root = Path(__file__).resolve().parents[1] / "offline_experiments/reach_ruckig/results"
    if not (root / "metrics_B.npz").exists():
        pytest.skip("local Phase 4C archive unavailable")
    # Fixed orientation in Phase 4C. Distances are invariant under the common frame change.
    with np.load(root / f"{scene:03}.npz") as f, np.load(root / "metrics_B.npz") as reference:
        m = f["next"][:, :3].astype(float)
        goal = f["next"][:, 36:]
        t, start, end = f["target"], f["before"], f["after"]
        results = [position_metrics(m[k], end[k], t[k], t[k], start[k], m[k], goal[k])
                   for k in range(200)]
        for field, column in [("planned_trajectory_displacement_m", "planned"),
                              ("measured_tracking_error_m", "tracking"),
                              ("active_target_distance_m", "residual"),
                              ("task_goal_distance_m", "distance")]:
            np.testing.assert_allclose([r[field] * 1000 for r in results], reference[column][scene], atol=1e-8)
        before = f["obs"][:, :3].astype(float)
        requests = [position_metrics(before[k], start[k], t[k], None, None, None, None)
                    for k in range(200)]
        np.testing.assert_allclose([r["requested_target_distance_m"] * 1000 for r in requests],
                                   reference["request"][scene], atol=1e-8)
        np.testing.assert_allclose([r["planning_gap_m"] for r in requests],
                                   reference["plan_gap"][scene], atol=1e-8)

def test_reach_only_config_needs_no_single_move_budget(tmp_path):
    roles = BASE["position_limits"].copy()
    del roles["translation_budget_m"]
    config = dict(BASE, position_limits=roles, approved_dynamics=APPROVED)
    limits = load(tmp_path, config, reach_only=True, require_approved_dynamics=True)
    assert limits.translation_budget_m is None
    m = (.25, .125, .5)
    hc.check_reach_target(m, m, (.35, .125, .5), limits)
    with pytest.raises(ValueError, match="tracking_error_limit"):
        hc.check_reach_target(m, (.275, .125, .5), (.35, .125, .5), limits)
    with pytest.raises(ValueError, match="position_limits"):
        load(tmp_path, config)
    with pytest.raises(ValueError, match="required for bounded motion"):
        hc.check_translation(m, m, (.251, .125, .5), limits)


def test_warning_transitions_and_fixed_target_window():
    from panda_deployment.reach_warnings import ReachWarnings
    events = []
    monitor = ReachWarnings(lambda *args, **kw: events.append((args, kw["warning_code"])))
    limits = Mock(tracking_error_limit_m=.02, target_error_limit_m=.02)
    for i in range(1201):
        monitor.motion(i * 5_000_000, .018, .017, (1, 0, 0), limits)
    assert monitor.trends == dict(tracking="stable", target="stalled", goal="unknown")
    assert len(events) == 6
    monitor.motion(6_050_000_000, .001, .001, (2, 0, 0), limits)
    assert monitor.trends["target"] == "unknown"
    assert len(events) == 9
    for stats in monitor.stats.values():
        assert stats["recovered"] and 5 <= stats["duration_s"] <= 6
    for i in range(5):
        monitor.motion(7_000_000_000 + i * 50_000_000, .001*i, .014-.001*i, (3, 0, 0), limits)
    assert monitor.trends["tracking"] == "growing"
    assert monitor.trends["target"] == "decreasing"
    for i in range(5):
        now = i * 250_000_000
        monitor.action(now, now-250_000_000, now, 125_000_000,
                       Mock(goal=(0, 0, 0), execution_tcp=(.01*(-1)**i, 0, 0)))
    assert monitor.trends["goal"] == "oscillating"
    assert {"goal_reversals", "observation_gap_s", "acceptance_gap_s"} <= monitor.stats.keys()


@pytest.mark.parametrize("case", ["overwrite", "gap", "reject", "join"])
def test_warnings_do_not_control_motion(tmp_path, monkeypatch, case):
    from panda_deployment.reach_warnings import ReachWarnings
    rows = summaries(monkeypatch)
    with monkeypatch.context() as patch:
        expected = replay(tmp_path, patch, hc.REACH_TASK, 17, case)
    row, = rows
    if case == "overwrite":
        assert row["severity"] == "INFO" and expected[0] == 6
        assert row["warning_summary"]["tracking_near_limit_m"]["maximum_value"] == pytest.approx(.017)
    else:
        assert row["severity"] == "FAULT"
    if case in ("gap", "join"):
        assert not row["warning_summary"]
    if case == "join":
        assert row["secondary_failures"][0]["severity"] == "FAULT"
    monkeypatch.setattr(ReachWarnings, "motion", Mock(side_effect=RuntimeError("broken diagnostics")))
    assert replay(tmp_path, monkeypatch, hc.REACH_TASK, 17, case) == expected


def test_warning_queue_shutdown_and_full_channel():
    from threading import Event
    from panda_deployment.reach_warnings import EventLog
    started, release = Event(), Event()

    def slow_handler(*args):
        started.set()
        release.wait(2)

    log = EventLog(Mock(log=slow_handler))
    try:
        assert log.send({"severity": "INFO"}) and started.wait(1)
        for _ in range(32):
            assert log.send({"severity": "WARNING"})
        assert not log.send({"severity": "WARNING"})
    finally:
        release.set()
        log.close()
    assert not log.worker.is_alive()


def test_scene_51_reversal_alert_is_persistent_not_chattering():
    from types import SimpleNamespace
    from panda_deployment.reach_warnings import ReachWarnings
    path = Path(__file__).resolve().parents[1] / "offline_experiments/reach_ruckig/results/051.npz"
    if not path.exists():
        pytest.skip("local Phase 4C archive unavailable")
    events = []
    monitor = ReachWarnings(lambda *args, **kw: events.append(kw["warning_code"]))
    period = 125_000_000
    with np.load(path) as data:
        for i, obs in enumerate(data["obs"]):
            monitor.action(i*period, None, i*period, period,
                           SimpleNamespace(goal=obs[36:], execution_tcp=obs[:3]))
    assert monitor.trends["goal"] == "oscillating"
    assert monitor.stats["goal_reversals"]["occurrence_count"] > 150
    assert 1 <= events.count("goal_reversals") <= 5


def test_ma_normal_speed_warning_recovery_and_stop():
    from types import SimpleNamespace
    from panda_deployment.diagnostics import configuration_summary

    limits = hc.Limits.ma20("ma_normal")
    summary = configuration_summary(limits, "action-task")
    assert summary["measured_ee_speed_warning_m_s"] == .040
    assert summary["measured_ee_speed_limit_m_s"] == .060
    baseline = hc.Limits.ma20("baseline_a")
    assert baseline.max_speed == .010 and baseline.measured_ee_speed_warning_m_s is None
    c = hc.Controller(None, FakeRobot(), limits, Mock(), stop_gripper=Mock())
    c.diagnostics.events = Mock()
    c.diagnostics.begin("unit", 1, "action-task", hc.LAB_REACH_TASK, 64, None)
    c.status = "moving"
    c.deadline_ns = hc.time.monotonic_ns() + 10**9
    c.raw = Mock(joint_contact=(0,)*7, joint_collision=(0,)*7, cartesian_contact=(0,)*6, cartesian_collision=(0,)*6)
    c.stop = Mock()
    def observe(x, y=0):
        c.sample = SimpleNamespace(estimated_cartesian_velocity_base=SimpleNamespace(linear_m_s=(x,y,0.)),
                                   robot_mode="Move", current_errors=(), ee_position_base_m=hc.HOME,
                                   host_observed_monotonic_ns=hc.time.monotonic_ns())
        c.diagnostics.observe_command(None, None, c.sample, limits.measured_ee_speed_warning_m_s)
    for x,y in ((.040,0), (.029,.029), (.041,0), (.060,0), (.040,0)):
        observe(x,y)
        hc.check_motion_safety(c.sample, c.raw, limits, active=True)
    events = [call.args[0] for call in c.diagnostics.events.send.call_args_list
              if call.args[0].get("warning_code") == "measured_ee_speed_m_s"]
    assert [(e["severity"], e["event"]) for e in events] == [("WARNING","onset"), ("INFO","recovered")]
    assert events[0]["value"] == pytest.approx(math.hypot(.029, .029))
    observe(.043,.043)
    c.supervise(policy_task=hc.LAB_REACH_TASK)
    c.stop.assert_called_once_with("motion_supervision_failed")
