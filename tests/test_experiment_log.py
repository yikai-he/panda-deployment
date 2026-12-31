"""Simulate independent policy and sender processes without ROS or devices."""
import csv
from contextlib import nullcontext
import hashlib
import json
from types import SimpleNamespace

import pytest

from helpers.perception import CAL, GOAL
from panda_deployment import experiment_log as log
from scripts import lab_perception as cli


def table(parent):
    with (parent / "summary.csv").open(newline="") as stream:
        return list(csv.DictReader(stream))


@pytest.mark.parametrize("sender_first", [False, True])
def test_shared_summary(tmp_path, sender_first):
    for stage in range(2):
        output = tmp_path / f"task-{stage}"
        output.mkdir()
        frames = output / "frames.jsonl"
        frames.touch()
        info = log.metadata("reach", "bc", None, {}, stage=stage)
        log.write_json(output / "experiment.json", info)

        def send(record):
            record("sent", dict(request_id="first"))
            record("receipt", dict(request_id="first", accepted=False))
            return dict(episode_outcome="action_rejected", rejection_reason="stale")

        result = dict(status="authorization_ended", episode_success=True, evaluation_complete=False)
        if sender_first:
            log.log_execution(frames, send)
        log.update_csv(output, info, result)
        if not sender_first:
            log.log_execution(frames, send)
        with pytest.raises(FileExistsError):
            log.log_execution(frames, send)
        assert [json.loads(line)["event"] for line in (output / "execution.jsonl").read_text().splitlines()] == [
            "sent", "receipt", "result"]
    rows = table(tmp_path)
    assert [r["stage"] for r in rows] == ["0", "1"]
    for row in rows:
        assert row["episode_success"] == "True" and row["evaluation_complete"] == "False"
        assert row["stop_reason"] == "stale" and row["execution_outcome"] == "action_rejected"
        assert (row["sent"], row["accepted"], row["rejected"]) == ("1", "0", "1")


def test_sender_error_preserves_other_csv(tmp_path):
    output = tmp_path / "run"
    output.mkdir()
    frames = output / "frames.jsonl"
    frames.touch()
    log.write_json(output / "experiment.json", dict(run_id="r"))
    path = tmp_path / "summary.csv"
    path.write_text("existing report")

    def fail(record):
        raise RuntimeError("ROS disconnected")

    with pytest.raises(RuntimeError, match="disconnected"):
        log.log_execution(frames, fail)
    assert path.read_text() == "existing report"
    event = json.loads((output / "execution.jsonl").read_text())
    assert event["event"] == "error" and event["data"]["type"] == "RuntimeError"


@pytest.mark.parametrize("failure", [None, RuntimeError, KeyboardInterrupt])
def test_formal_episode_metadata_and_partial_summary(tmp_path, monkeypatch, failure):
    output = tmp_path / "trial"
    weights = tmp_path / "best.pt"
    weights.write_bytes(b"fixture")
    episode = tmp_path / "ep"
    episode.write_text(json.dumps(dict(task="reach", ipc_directory="ipc", goal_world_m=GOAL)))
    calibration = tmp_path / "cal"
    calibration.write_text(json.dumps(CAL))
    live = tmp_path / "camera"
    live.write_text(json.dumps(dict(live=dict(camera=dict(frame_id="camera"), source=dict(no_frame_timeout_s=12.5)))))
    monkeypatch.setattr(cli, "LabPolicy", lambda *a, **k: SimpleNamespace(source="native_sac"))
    monkeypatch.setattr(cli, "validate_camera", lambda _: None)
    def source(backend, *, no_frame_timeout_s):
        assert no_frame_timeout_s == 12.5
        return nullcontext(backend)

    monkeypatch.setattr(cli, "LiveFrameSource", source)

    def simulate(frames, build, decisions, *a, **kw):
        assert (output / "experiment.json").is_file()
        with (output / "frames.jsonl").open("w") as stream:
            for i, value in enumerate((0., .0125, .033)):
                log.write_frame(stream, dict(episode=dict(completed_intervals=i, distance_m=value)), decisions)
            log.write_frame(stream, {"scheduler": "lost"}, decisions)
        decisions.episode.metrics.record(3, True)
        if failure:
            raise failure("terminated")
        decisions.episode.metrics.record(200, False)
        return dict(status="horizon", executed_steps=200, timing_ms=dict(policy=dict(p50=1., p95=2.)),
                    **decisions.episode.report())

    monkeypatch.setattr(cli, "run_live", simulate)
    with pytest.raises(failure) if failure else nullcontext():
        cli.run_perception("reach", episode=episode, output=output, live=live, calibration=calibration,
                           checkpoint=weights, task_stream=True, experiment="trial", stage="07", seed=0)
    info = json.loads((output / "experiment.json").read_text())
    summary = json.loads((output / "episode.json").read_text())
    row, = table(tmp_path)
    assert info["run_id"] == row["run_id"] == summary["run_id"]
    assert summary["minimum_tcp_distance_m"] == .0125 and summary["last_tcp_distance_m"] == .033
    assert row["checkpoint_sha256"] == hashlib.sha256(b"fixture").hexdigest()
    assert info["config_sha256"]["episode"] == log.digest(episode)
    assert row["seed"] == "0" and row["stage"] == "07" and row["experiment"] == "trial"
    assert row["episode_success"] == "True" and row["first_success_step"] == "3"
    if failure:
        assert not summary["evaluation_complete"] and summary["error_type"] == failure.__name__
        assert row["status"] == ("error" if failure is RuntimeError else "interrupted")
    else:
        assert row["final_success"] == "False" and row["policy_p95_ms"] == "2.0"


@pytest.mark.parametrize("complete,hit,label", [
    (True, True, "SUCCESS"), (True, False, "FAILURE"), (False, True, "INCOMPLETE")])
def test_readable_summary(tmp_path, capsys, complete, hit, label):
    log.write_json(tmp_path / "episode.json", dict(
        task="reach", evaluation_complete=complete, task_success=hit if complete else None,
        episode_success=hit, final_success=False if complete else None,
        first_success_step=18 if hit else None, observed_steps=157, success_steps=141 if hit else 0,
        success_ratio=141/157 if hit else 0, pause_count=1, recovery_count=int(complete),
        pause_duration_s=1.2, executed_steps=200 if complete else 163, horizon=200))
    (tmp_path / "frames.jsonl").write_text("\n".join(
        json.dumps(dict(episode=dict(completed_intervals=i, distance_m=v)))
        for i,v in enumerate([0., .01468, .021895])))
    log.print_summary(tmp_path, dict(motion_result=dict(reason="task_step_limit" if complete else "timeout")))
    text = (tmp_path / "summary.txt").read_text()
    assert text in capsys.readouterr().out and label in text.splitlines()[0]
    assert "14.68 mm" in text and ("21.89" in text or "21.90 mm" in text)
    if not complete:
        assert "Goal reached yes" in text and "At goal on final step unknown" in text and "timeout" in text


def test_fault_summary_uses_last_receipt_and_reports_controller_detail(tmp_path):
    log.write_json(tmp_path / "episode.json", dict(
        task="reach", horizon=200, task_success=True, evaluation_complete=True,
        episode_success=True, final_success=False))
    result = dict(episode_outcome="fault", task_steps_remaining=63, motion_result=dict(
        reason="motion_supervision_failed", status="failed", session_id="abc",
        detail="Expected Idle after perception stop, got Move"))
    log.print_summary(tmp_path, result)
    text = (tmp_path / "summary.txt").read_text()
    assert "INCOMPLETE" in text and "Executed steps 137/200" in text
    assert "Stop reason  motion_supervision_failed" in text
    assert "Controller detail  Expected Idle" in text and "Controller session  abc" in text
    assert text.isascii()


@pytest.mark.parametrize("x,yaw", [(662.255, 3.18), (610., 12.)])
def test_button_outside_training_summary(tmp_path, x, yaw):
    from scripts.lab_session import auto_eligible
    from panda_deployment.tasks.button import button_placement
    import numpy as np
    a = np.radians(yaw)
    rotation = [[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]]
    goal = [x/1000, -.0501, .2048]
    cap = dict(position_base_m=[*goal[:2], .2198], rotation_base=rotation)
    placement = button_placement(cap, np.array(goal))
    assert not placement["in_training_range"] and placement["goal_in_target_workspace"]
    setup = dict(task="button", setup_valid=True, goal_source="auto", goal_base_m=goal, placement=placement)
    assert auto_eligible("button", setup)
    log.write_json(tmp_path / "setup.json", setup)
    log.write_json(tmp_path / "episode.json", dict(task="button", task_success=True, evaluation_complete=True))
    log.print_summary(tmp_path)
    text = (tmp_path / "summary.txt").read_text()
    assert "SUCCESS" in text and "outside training range" in text
    assert f"{x:.1f}" in text and f"{yaw:+.1f}" in text


@pytest.mark.parametrize("task,x,y,travel", [
    ("reach", .620, 0, 0), ("hammer", .600, -.038, 0),
    ("push_cuboid", .540, -.038, .150), ("button", .640, -.038, 0),
    ("window_open", .550, .091, .130), ("window_close", .560, -.167, .080),
])
def test_training_deviation_warns_and_allows_auto(tmp_path, task, x, y, travel):
    import numpy as np
    from scripts.lab_session import auto_eligible
    from panda_deployment.tasks.button import button_placement
    from panda_deployment.tasks.push import push_placement
    from panda_deployment.lab_tasks import WINDOW_TASKS, xy_placement
    from panda_deployment.tasks.window import placement

    start = [x, y, .180]
    goal = [x + travel, y, .180]
    primary = dict(position_base_m=start, rotation_base=np.eye(3))
    if task in WINDOW_TASKS:
        report = placement(task, start, goal, -.040)
    elif task == "push_cuboid":
        report = push_placement(primary)
    elif task == "button":
        report = button_placement(primary, np.array(goal))
    else:
        report = xy_placement(task, start)
    assert report["in_training_range"] is False
    setup = dict(task=task, setup_valid=True, goal_source="auto", goal_base_m=goal, placement=report)
    assert auto_eligible(task, setup)
    log.write_json(tmp_path / "setup.json", setup)
    log.write_json(tmp_path / "episode.json", dict(task=task, evaluation_complete=True, task_success=False))
    log.print_summary(tmp_path)
    assert "WARNING outside training range" in (tmp_path / "summary.txt").read_text()

@pytest.mark.parametrize("value", [None, .015])
def test_new_reach_summary_never_reopens_frames(tmp_path, monkeypatch, value):
    path = tmp_path / "frames.jsonl"
    path.touch()
    log.write_json(tmp_path / "episode.json", dict(task="reach", minimum_tcp_distance_m=value,
                                                   last_tcp_distance_m=value))
    original = type(path).open

    def checked_open(self, *args, **kwargs):
        assert self != path
        return original(self, *args, **kwargs)

    monkeypatch.setattr(type(path), "open", checked_open)
    log.print_summary(tmp_path)
    assert ("15.00 mm" in (tmp_path / "summary.txt").read_text()) == (value is not None)


def test_package_metadata(tmp_path, monkeypatch):
    monkeypatch.setattr(log, "ROOT", tmp_path)
    (tmp_path / "LAB_COMMIT").write_text("a" * 40 + "\n")
    info = log.metadata("reach", "native_sac", None, {})
    assert info["git_commit"] == "a" * 40
    assert "git_dirty" not in info
