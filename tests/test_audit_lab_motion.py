import json
from zipfile import ZipFile

import pytest

from tools.audit_lab_motion import audit, contact_index


def log(path, events, score=None):
    text = "".join(json.dumps(dict(event=event, data=data)) + "\n" for event, data in events)
    if path.suffix == ".zip":
        with ZipFile(path, "w") as archive:
            archive.writestr("run/execution.jsonl", text)
            archive.writestr("run/episode.json", json.dumps(score))
    else:
        (path / "execution.jsonl").write_text(text)


def test_reflex_and_overlapping_clips(tmp_path):
    receipt = dict(accepted=True, session_id="a", arm_submitted=True,
                   target_limit_reasons=["training_target_bounds", "dynamic_tcp_workspace"],
                   requested_xyz_m=[0, 0, -.02], submission_tcp_world_m=[0, 0, .04],
                   target_tcp_world_m=[0, 0, .03])
    motion = dict(reason="motion_supervision_failed", detail="errors=('cartesian_reflex',)")
    log(tmp_path, [("receipt", receipt), ("result", dict(receipt, motion_result=motion))])
    row = audit(tmp_path, {})
    assert row["termination"] == "hardware_reflex" and row["task_success"] is None
    assert row["accepted"] == row["clipped"] == 1
    assert row["edits"][0]["target_delta_z_mm"] == -10
    assert row["contact"] is None


@pytest.mark.parametrize("outcome,complete,termination,verdict", [
    ("horizon", True, "completed", False), ("success", False, "completed", None),
    ("perception_timeout", True, "perception_failure", None),
    ("action_rejected", True, "controller_interruption", None),
    ("manual_stop", True, "manual_stop", None),
])
def test_score_requires_completed_evaluation(tmp_path, outcome, complete, termination, verdict):
    path = tmp_path / "run.zip"
    log(path, [("result", dict(episode_outcome=outcome))],
        dict(evaluation_complete=complete, task_success=False))
    row = audit(path, {})
    assert row["termination"] == termination and row["task_success"] is verdict


def test_trace_matching_and_stale_errors(tmp_path):
    motion = dict(session_id="a", command_sequence=3, reason="motion_supervision_failed")
    log(tmp_path, [("result", dict(motion_result=motion))])
    path = tmp_path / "other.json"
    sample = dict(last_motion_errors=["cartesian_reflex"], command_sequence=3, cartesian_contact=[1])
    path.write_text(json.dumps(dict(session="a", samples=[sample], stop_confirmed=False)))
    contacts = contact_index([path])
    row = audit(tmp_path, contacts)
    assert row["termination"] == "controller_interruption"
    assert row["contact"]["stop_confirmed"] is False
    motion["command_sequence"] = 4
    log(tmp_path, [("result", dict(motion_result=motion))])
    with pytest.raises(ValueError, match="final command"):
        audit(tmp_path, contacts)
    with pytest.raises(ValueError, match="duplicate"):
        contact_index([path, path])


def test_missing_and_mixed_sessions(tmp_path):
    receipt = dict(accepted=True, session_id="a")
    log(tmp_path, [("receipt", receipt)])
    row = audit(tmp_path, {})
    assert row["termination"] == "incomplete" and row["missing_limit_info"] == 1
    log(tmp_path, [("receipt", receipt), ("result", dict(session_id="b"))])
    with pytest.raises(ValueError, match="mixed"):
        audit(tmp_path, {})


def test_reference_bands_are_disjoint_and_only_count_accepted_receipts(tmp_path):
    events = [("receipt", dict(accepted=True, actual_ee_speed_m_s=speed,
                               measured_to_commanded_ee_m=error))
              for speed, error in [(0.04, 0.036), (0.08, 0.045), (0.081, 0.046), (None, None)]]
    events.append(("receipt", dict(accepted=False, actual_ee_speed_m_s=1)))
    log(tmp_path, events)
    bands = audit(tmp_path, {})["receipt_bands"]
    keys = ("normal", "warning_only", "over_limit", "missing")
    assert [bands["actual_ee_speed_m_s"][k] for k in keys] == [1, 1, 1, 1]
    assert [bands["measured_to_commanded_ee_m"][k] for k in keys] == [0, 2, 1, 1]
    assert bands["measured_to_target_ee_m"]["missing"] == 4


@pytest.mark.parametrize("value", [-1, True, float("nan"), float("inf")])
def test_invalid_distance_is_not_normal(tmp_path, value):
    log(tmp_path, [("receipt", dict(accepted=True, measured_to_target_ee_m=value))])
    with pytest.raises(ValueError, match="invalid measured_to_target"):
        audit(tmp_path, {})


def test_reference_matches_lab_limits():
    from panda_deployment.franky_motion import Limits
    from panda_deployment.lab_tasks import HOME_TASKS
    from panda_deployment.motion_warnings import NEAR_FRACTION
    from tools.audit_lab_motion import REFERENCE

    for task in HOME_TASKS:
        limits = Limits.lab_task(task)
        assert REFERENCE["actual_ee_speed_m_s"] == (limits.measured_ee_speed_warning_m_s, limits.max_speed)
        assert REFERENCE["measured_to_commanded_ee_m"] == pytest.approx(
            (NEAR_FRACTION * limits.tracking_error_limit_m, limits.tracking_error_limit_m))
        assert REFERENCE["measured_to_target_ee_m"] == pytest.approx(
            (NEAR_FRACTION * limits.target_error_limit_m, limits.target_error_limit_m))


def test_trace_first_observations_and_missing_start(tmp_path):
    path = tmp_path / "trace.json"
    rows = [dict(robot_ms=10, cartesian_contact=[0, 0, 1], tilt_deg=0.7,
                 last_motion_errors=["cartesian_reflex"]),
            dict(robot_ms=28, cartesian_contact=[1, 0, 1], cartesian_collision=[0, 0, 1],
                 current_errors=["cartesian_reflex"], ee_xyzw=[0, 0, 0, 1])]
    path.write_text(json.dumps(dict(session="a", samples=rows)))
    trace = contact_index([path])["a"]
    first = trace["first_observed"]
    assert first["cartesian_contact"] == dict(sample=1, robot_ms=10, axes=[3])
    assert first["cartesian_collision"]["sample"] == first["cartesian_reflex"]["sample"] == 2
    assert trace["peak_tilt_deg"] == 0.7
    assert trace["peak_rotation_from_start_deg"] is None


def test_trace_rotation_includes_yaw_and_handles_quaternion_sign(tmp_path):
    path = tmp_path / "trace.json"
    rows = [dict(ee_xyzw=[0, 0, 0, -1]), dict(ee_xyzw=[0, 0, 0.5, 0.75**0.5], tilt_deg=0)]
    path.write_text(json.dumps(dict(session="a", samples=rows, start_xyzw=[0, 0, 0, 1])))
    trace = contact_index([path])["a"]
    assert trace["peak_tilt_deg"] == 0
    assert trace["peak_rotation_from_start_deg"] == pytest.approx(60)


def test_resume_count_only_from_accepted_receipts(tmp_path):
    receipt = dict(accepted=True, pause_duration_ms=0)
    log(tmp_path, [("receipt", dict(receipt, accepted=False)), ("receipt", receipt), ("result", receipt)])
    assert audit(tmp_path, {})["recorded_resumes"] == 1
