"""Reach termination diagnostics, with no device or live ROS."""
import pytest
from types import SimpleNamespace as NS

from panda_deployment.diagnostics import EpisodeDiagnostics
from test_controller_replay import hc, replay, summaries


@pytest.mark.parametrize("case", ["forward", "zero", "final_timeout", "stop", "confirmation", "watchdog"])
def test_lifecycle(tmp_path, monkeypatch, case):
    rows = summaries(monkeypatch)
    replay(tmp_path, monkeypatch, hc.REACH_TASK, 0, case)
    row, = rows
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


def test_lab_goal_is_geometry_only():
    d = EpisodeDiagnostics()
    d.geometry_adapter = hc.load_preview_adapter(
        hc.Path(hc.__file__).resolve().parents[1] / "configs/policy_reach_lab_v3.example.yaml")
    d.begin("a", 0, "action-task", hc.LAB_REACH_TASK, 1, None)
    a = d.geometry_adapter
    a.diagnostic_goal_world_m = hc.transform_point(a.world_from_base, (.4, 0, .1)).tolist()
    sample = NS(robot_time_ms=12, robot_mode="Idle", ee_position_base_m=(.4, 0, .1 + a.tcp_offset_in_ee[2]),
                ee_quaternion_base_xyzw=(1,0,0,0))
    d.endpoint(sample)
    life = d.lifecycle("stop_requested")
    assert life["idle_geometry"]["inside_radius"]
    assert life["idle_geometry"]["distance_m"] == pytest.approx(0)
    assert life["local_radius_m"] == .035
    assert life["task_success"] is None
    d.begin("b", 0, "action-task", hc.LAB_REACH_TASK, 2, None)
    a.diagnostic_goal_world_m = None
    d.endpoint(sample)
    assert d.endpoint_geometry is None


def test_deadline_can_expire_during_final_delay(tmp_path, monkeypatch):
    # Force a shorter budget in the fake clock only. The real motion deadline
    # can also leave less than one final delay.
    monkeypatch.setattr(hc, "STOP_WAIT_S", .12)
    rows = summaries(monkeypatch)
    replay(tmp_path, monkeypatch, hc.REACH_TASK, 0, "overwrite")
    row, = rows
    life = row["reach_lifecycle"]
    assert life["final_budget_s"] == .12
    assert life["final_motion_submitted"] and life["steps_exhausted"]
    assert life["final_sdk_joined_before_stop"] and life["final_idle_before_stop"]
    assert not life["normal_step_limit_end"]
    assert row["primary_failure_code"] == "controlled_stop_not_stationary"
    assert life["final_timeout_phase"] == "idle_observed_before_deadline"
