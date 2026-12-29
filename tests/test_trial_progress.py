import csv
from collections import Counter
from pathlib import Path

from scripts.trial_progress import TARGET, progress


def test_reach_plan():
    path = Path(__file__).resolve().parents[1] / "configs/defaults/reach_plan_20.csv"
    with path.open() as stream:
        plan = list(csv.DictReader(stream))
    assert [int(r["trial"]) for r in plan] == list(range(1, TARGET+1))
    counts = Counter((r["base_x_mm"], r["base_y_mm"]) for r in plan)
    assert sorted(counts.values()) == [3, 3, 3, 3, 4, 4]


def test_task_progress(tmp_path, capsys):
    for task in ("reach", "hammer"):
        folder = tmp_path / "outputs/trials" / task / "expert"
        folder.mkdir(parents=True)
        (folder / "summary.csv").write_text(
            "task,run_id,directory,accepted,executed_steps,evaluation_complete,execution_outcome,"
            "episode_success,final_success,git_commit,checkpoint_sha256\n"
            f"{task},1,a,12,12,True,horizon,True,False,A,B\n"
            + f"{task},2,b,2,,False,fault,,,A,B\n"
            + f"{task},3,c,0,,False,,,,A,B\n")
        progress(tmp_path, task, "expert")
        text = capsys.readouterr().out
        assert "executed 2/20   remaining 18" in text
        assert "complete 1   incomplete 1   review 1" in text
        assert "episode_success 1/1" in text and "final_success 0/1" in text
