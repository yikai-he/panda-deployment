"""Pure geometry, recorded samples and the existing fake controller."""
import math
from pathlib import Path
from unittest.mock import Mock

import numpy as np
import pytest

from panda_deployment.cartesian_home import HOME
from panda_deployment.control_protocol import COMMAND_TTL_NS, REACH_TASK, RobotCommand
from panda_deployment.controller import ARM_WINDOW_NS
from panda_deployment.franky_motion import check_motion_safety, check_reach_target, check_translation
from panda_deployment.diagnostics import EpisodeDiagnostics, event_category, geometry, position_metrics

from helpers.hardware import FakeRobot, reach_submission_fixture
from helpers.limits import BASE, APPROVED, load
from helpers.replay import summaries
from scripts import panda_hardware_controller as hc


@pytest.mark.parametrize("rejected", [False, True])
def test_reach_active_target_excess_warns(tmp_path, monkeypatch, rejected):
    rows = summaries(monkeypatch)
    robot = FakeRobot()
    limits = load(tmp_path, dict(BASE, approved_dynamics=APPROVED))
    c = hc.Controller(None, robot, limits, Mock(), stop_gripper=lambda: (None, None))
    c.read()
    c.read()
    c._admission_issue = Mock(return_value=None)  # Synthetic pose for active supervision.
    assert c.arm(policy=hc.LAB_REACH_TASK, steps=3) is None
    c.start = c.sample
    c.status = "moving"
    c.command = RobotCommand(c.session_id, 1, hc.time.time_ns(), COMMAND_TTL_NS,
                                (.28, .125, .5), (0., 0., 0., 1.))
    c.diagnostics.request(1, c.command.target_ee_position_base_m)
    c.diagnostics.accept(hc.time.monotonic_ns(), False)
    c.joined = True
    c.supervise()
    assert c.status == "moving" and c.fault_reason is None
    if rejected:
        c.diagnostics.request(2, (.26, .125, .5))
        c.diagnostics.reject("stop_requested")
    c._summary("moving", "stop_requested")
    row, = rows
    assert row["warning_summary"]["target_over_limit_m"]["maximum_value"] == pytest.approx(.03)
    assert row["measured_to_target_ee_m"] == pytest.approx(.01 if rejected else .03)
    assert row["active_geometry"]["measured_to_target_ee_m"] == pytest.approx(.03)
    assert row["measured_to_commanded_ee_m"] == 0


def test_reach_expiry_invalid_and_clipping():
    adapter, controller, associated = reach_submission_fixture()
    controller._summary = Mock()
    diag = controller.diagnostics = EpisodeDiagnostics()
    diag.begin("unit", 1, "action-task", REACH_TASK, 5, None)
    controller.status = "armed"
    now = hc.time.monotonic_ns()
    controller.arm_until_ns = now + ARM_WINDOW_NS

    def send(action, stamp):
        req = hc.ActionPreview(controller.session_id, 2, "f"*32, action, True, True, REACH_TASK)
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
    check_reach_target(m, m, (.35, .125, .5), limits)
    check_reach_target(m, (.275, .125, .5), (.35, .125, .5), limits)
    with pytest.raises(ValueError, match="position_limits"):
        load(tmp_path, config)
    with pytest.raises(ValueError, match="required for bounded motion"):
        check_translation(m, m, (.251, .125, .5), limits)


def test_warning_transitions_and_fixed_target_window():
    from panda_deployment.diagnostics import ReachWarnings
    events = []
    monitor = ReachWarnings(lambda *args, **kw: events.append((args, kw["warning_code"])))
    limits = Mock(tracking_error_limit_m=.02, target_error_limit_m=.02)
    for i in range(1201):
        monitor.motion(i * 5_000_000, .018, .017, (1, 0, 0), limits)
    assert monitor.trends == dict(tracking="stable", target="stalled", goal="unknown")
    assert events == [(("INFO", "onset"), "target_stalled_m")]
    monitor.motion(6_050_000_000, .001, .001, (2, 0, 0), limits)
    assert monitor.trends["target"] == "unknown"
    assert events[1:] == [(("INFO", "recovered"), "target_stalled_m")]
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


def test_warning_queue_shutdown_and_full_channel():
    from threading import Event
    from panda_deployment.diagnostics import EventLog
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
    from panda_deployment.diagnostics import ReachWarnings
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
    assert "goal_reversals" not in events


def test_lab_reach_speed_warning_recovery_and_overrun():
    from types import SimpleNamespace
    from panda_deployment.diagnostics import configuration_summary

    limits = hc.Limits.lab_reach()
    summary = configuration_summary(limits, "action-task")
    assert summary["measured_ee_speed_warning_m_s"] == .040
    assert summary["measured_ee_speed_limit_m_s"] == .080
    c = hc.Controller(None, FakeRobot(), limits, Mock(), stop_gripper=Mock())
    c.diagnostics.events = Mock()
    c.diagnostics.begin("unit", 1, "action-task", hc.LAB_REACH_TASK, 64, None)
    c.status = "moving"
    c.raw = Mock(joint_contact=(0,)*7, joint_collision=(0,)*7, cartesian_contact=(0,)*6, cartesian_collision=(0,)*6)
    c.raw.O_T_EE_c = [1,0,0,0, 0,1,0,0, 0,0,1,0, *HOME,1]
    c.stop = Mock()
    def observe(x, y=0):
        c.sample = SimpleNamespace(estimated_cartesian_velocity_base=SimpleNamespace(linear_m_s=(x,y,0.)),
                                   robot_mode="Move", current_errors=(), ee_position_base_m=HOME,
                                   ee_quaternion_base_xyzw=(0,0,0,1),
                                   host_observed_monotonic_ns=hc.time.monotonic_ns())
        c.diagnostics.observe_command(None, None, c.sample, limits.measured_ee_speed_warning_m_s)
    for x,y in ((.040,0), (.029,.029), (.041,0), (.0603598,0), (.080,0), (.040,0)):
        observe(x,y)
        check_motion_safety(c.sample, c.raw, limits, active=True)
    events = [call.args[0] for call in c.diagnostics.events.send.call_args_list
              if call.args[0].get("warning_code") == "measured_ee_speed_m_s"]
    assert not events
    assert c.diagnostics.warnings.stats["measured_ee_speed_m_s"]["recovered"]
    c.joined = False
    c.robot.poll_motion = Mock(return_value=False)
    observe(.057,.057)
    c.supervise()
    c.stop.assert_not_called()
    assert "speed_over_limit_m_s" in c.diagnostics.warnings.stats


def test_repeated_gap_escalates_once_per_incident():
    from panda_deployment.diagnostics import ReachWarnings
    events = []
    monitor = ReachWarnings(lambda *args, **kw: events.append(args))
    for i, active in enumerate([True, True, True, True, False, True, False]):
        monitor.check("acceptance_gap_s", i * 6_000_000_000, active, .2)
    assert events == [("INFO", "onset"), ("WARNING", "persistent"), ("INFO", "recovered"),
                      ("INFO", "onset"), ("INFO", "recovered")]
    assert monitor.stats["acceptance_gap_s"]["occurrence_count"] == 5


def test_lab_contact_once_per_incident_and_home_reminders_preserved():
    from panda_deployment.diagnostics import ReachWarnings
    emit = Mock()
    lab = ReachWarnings(emit)
    for i, active in enumerate([True, True, False, True]):
        lab.check("joint_contact", i * 6_000_000_000, active, 1)
    assert [call.args for call in emit.call_args_list] == [
        ("WARNING", "onset"), ("INFO", "recovered"), ("WARNING", "onset")]
    emit.reset_mock()
    home = ReachWarnings(emit, home=True)
    for i in range(2):
        home.check("measured_ee_speed_m_s", i * 6_000_000_000, True, .07)
    assert [call.args for call in emit.call_args_list] == [("WARNING", "onset"), ("WARNING", "persistent")]


def test_gripper_telemetry_is_counted_without_routine_console_events():
    diag = EpisodeDiagnostics()
    diag.begin("unit", 1, "action-task", hc.LAB_REACH_TASK, 64, None)
    diag.events = Mock()
    diag.event("INFO", "robotiq_sent", sent_ns=1)
    diag.event("INFO", "robotiq_ack", ack_ms=1, feedback_ns=1000001)
    for i, width in enumerate([.03, .02, None, None, .01]):
        diag.record_opening(i, {"host_observed_monotonic_ns": i}, width)
    assert [c.args[0]["severity"] for c in diag.events.send.call_args_list] == ["WARNING", "INFO"]
    assert diag.echo_count == 1 and len(diag.gripper_events) == 2


def test_first_inside_step_uses_accepted_input_and_resets():
    diag = EpisodeDiagnostics()
    diag.period_ns = 125_000_000
    for distances, expected in [([.2, .01, .02, .2], 2), ([.3, .2], None)]:
        diag.begin("unit", 0, "action-task", hc.LAB_REACH_TASK, 10, None)
        for step, x in enumerate(distances, 1):
            candidate = Mock(actual_ee_base_m=(x, 0, 0), candidate_ee_target_base_m=(x, 0, 0),
                             delta_policy_world_m=(0, 0, 0))
            diag.request(step)
            diag.record_reach(candidate, dict(observation_tcp_world_m=[0, 0, 0],
                                              submission_tcp_world_m=[x, 0, 0]), (x, 0, 0), (0, 0, 0))
            diag.accept(step * diag.period_ns, True)
        assert diag.lifecycle("task_step_limit")["first_inside_at_accepted_input"] == expected
        assert diag.diagnostic_errors == 0


@pytest.mark.parametrize("reason,category", [
    ("expired_or_unknown_xyz_state", "expired_action"),
    ("expired_or_future_command", "expired_action"),
    ("arm_window_expired", "expired_action"),
    ("tracking_error_limit", "tracking_error"),
    ("backend_apply_failed", "hardware_fault"),
    ("invalid_or_stale_robot_state", "hardware_fault"),
    ("stop_requested", "controlled_stop"),
])
def test_rejection_and_failure_classification(reason, category):
    diag = EpisodeDiagnostics()
    diag.begin("unit", 0, "action-task", hc.LAB_REACH_TASK, 3, None)
    diag.reject(reason)
    assert diag.rejection_category == event_category(reason) == category
    diag.failed_check = "workspace"
    diag.reject(reason)
    expected = "tracking_error" if reason == "tracking_error_limit" else "target_validation_failure"
    diag.fail("task_action_rejected")
    assert diag.failure_category == expected


def test_summary_translation_budget_uses_both_legs_and_requires_complete_sample():
    measured, commanded, target = (0, 0, 0), (.003, 0, 0), (.003, .004, 0)
    row = geometry(measured, commanded, target, .010)
    assert row["measured_to_target_ee_m"] == pytest.approx(.005)
    assert row["combined_translation_budget_m"] == pytest.approx(.007)
    assert row["remaining_translation_budget_m"] == pytest.approx(.003)
    partial = geometry(measured, None, target, .010)
    assert partial["measured_to_target_ee_m"] == row["measured_to_target_ee_m"]
    assert partial["combined_translation_budget_m"] is None
    assert partial["remaining_translation_budget_m"] is None
