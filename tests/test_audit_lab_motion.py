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
