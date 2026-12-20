import csv
import json
from unittest.mock import Mock

import pytest

from scripts import panda_workspace_suite as suite


def test_preview_and_start(monkeypatch, capsys):
    monkeypatch.setattr(suite, "run_one", Mock(side_effect=AssertionError))
    assert suite.main([]) == 0
    assert "共 33 轮" in capsys.readouterr().out
    assert suite.plan("front:100")[0] == ("front", 100)
    assert len(suite.plan("front:100")) == 31
    for face, stages in suite.STAGES.items():
        assert suite.Probe(face).distance == pytest.approx(stages[-1] / 1000)
    with pytest.raises(SystemExit):
        suite.main(["--start", "down:60", "--execute"])


@pytest.mark.parametrize("failure", ["cancel", "fault", "no_return", "wrong_face", "none"])
def test_separate_rounds(tmp_path, monkeypatch, failure):
    def child(folder, face, mm):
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
    if failure in ("cancel", "none"):
        assert suite.run(suite.plan("down:30"), out) == int(failure == "cancel")
    else:
        with pytest.raises((RuntimeError, ValueError)):
            suite.run(suite.plan("down:30"), out)
    assert run_one.call_count == {"none": 2, "cancel": 0}.get(failure, 1)
    with (out / "summary.csv").open() as f:
        rows = list(csv.DictReader(f))
    assert [r["status"] for r in rows] == {"none": ["passed"]*2, "cancel": []}.get(failure, ["incomplete"])
