import csv
import json
from unittest.mock import Mock

import pytest

from maintenance import panda_workspace_suite as suite


def test_preview_and_start(monkeypatch, capsys):
    monkeypatch.setattr(suite, "run_one", Mock(side_effect=AssertionError))
    assert suite.main([]) == 0
    assert "共 33 轮" in capsys.readouterr().out
    assert suite.main(["--max-only"]) == 0
    assert "共 6 轮" in capsys.readouterr().out
    assert suite.plan(None, max_only=True) == [
        ("front", 280), ("back", 180), ("left", 180),
        ("right", 180), ("up", 280), ("down", 40)]
    with pytest.raises(SystemExit):
        suite.main(["--max-only", "--start", "front:100"])
    assert suite.plan("front:100")[0] == ("front", 100)
    assert len(suite.plan("front:100")) == 31
    for face, stages in suite.STAGES.items():
        assert suite.Probe(face).distance == pytest.approx(stages[-1] / 1000)
    with pytest.raises(SystemExit):
        suite.main(["--start", "down:60", "--execute"])


@pytest.mark.parametrize("failure", ["cancel", "fault", "no_return", "wrong_face", "none"])
@pytest.mark.parametrize("max_only", [False, True])
def test_separate_rounds(tmp_path, monkeypatch, failure, max_only):
    steps = suite.plan(None, max_only=True) if max_only else suite.plan("down:30")
    def child(folder, face, mm):
        if max_only and failure == "cancel":
            raise KeyboardInterrupt
        if failure == "fault":
            return 2
        with (folder / "motion-test-1.jsonl").open("w") as log:
            def write(event, **data):
                print(json.dumps(dict(event=event, data=data)), file=log)
            for _ in range(200):
                write("request")
                write("state", cartesian_velocity_base=[.001, 0, 0, 0, 0, 0])
                write("receipt", accepted=True, measured_to_commanded_ee_m=.0007)
            write("result", status="stopped", reason="task_step_limit")
            if failure != "no_return":
                write("probe_complete", face="left" if failure == "wrong_face" else face,
                      target_tcp_base_m=suite.Probe(face, mm).point(99), home_error_mm=.6,
                      sampled_min_margin_mm=20., target_hits=10)
        return 0
    run_one = Mock(side_effect=child)
    monkeypatch.setattr(suite, "run_one", run_one)
    monkeypatch.setattr("builtins.input", Mock(side_effect=["" if failure == "cancel" else "down:30", "down:40"]))
    out = tmp_path / "run"
    if max_only:
        monkeypatch.setattr("builtins.input", Mock(side_effect=AssertionError))
    if max_only and failure == "cancel":
        with pytest.raises(KeyboardInterrupt):
            suite.run(steps, out, max_only=True)
    elif failure in ("cancel", "none"):
        assert suite.run(steps, out, max_only=max_only) == int(failure == "cancel")
    else:
        with pytest.raises((RuntimeError, ValueError)):
            suite.run(steps, out, max_only=max_only)
    count = len(steps) if failure == "none" else int(max_only or failure != "cancel")
    assert [call.args[1:] for call in run_one.call_args_list] == steps[:count]
    with (out / "summary.csv").open() as f:
        rows = list(csv.DictReader(f))
    assert [r["status"] for r in rows] == ["passed" if failure == "none" else "incomplete"] * count
