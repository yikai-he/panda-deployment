"""Read one policy group's summary without connecting to ROS or the camera."""
import csv
from pathlib import Path
import re
import sys

TARGET = 20


def progress(root, task, trial):
    if not re.fullmatch(r"[a-z_]+", task) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,79}", trial):
        raise SystemExit("Invalid task or trial name")
    group = root / "outputs" / "trials" / task / trial
    if not group.is_dir():
        raise SystemExit(f"No such trial group: {group}")
    rows = {}
    if (group / "summary.csv").is_file():
        with (group / "summary.csv").open(encoding="utf-8-sig", newline="") as stream:
            for row in csv.DictReader(stream):
                if row["task"] == task:
                    rows[row["run_id"] or row["directory"]] = row
    missing = {p.name for p in group.glob(task + "_real_*") if p.is_dir()} - {
        row["directory"] for row in rows.values()}
    executed = [r for r in rows.values() if any(int(r[k] or 0) > 0 for k in ("executed_steps", "accepted"))]
    complete = [r for r in executed if r["evaluation_complete"].lower() == "true"
                and r["execution_outcome"] in ("success", "horizon")
                and all(r[k].lower() in ("true", "false") for k in ("episode_success", "final_success"))]
    n = len(executed)
    print(f"{task} / {trial}   executed {n}/{TARGET}   remaining {max(0, TARGET-n)}")
    print(f"complete {len(complete)}   incomplete {n-len(complete)}   review {len(rows)-n+len(missing)}")
    if n > TARGET:
        print("Over target. All recorded attempts included.")
    if len({(r["git_commit"], r["checkpoint_sha256"]) for r in executed}) > 1:
        print("Mixed commits or checkpoints. Check the group before comparing results.")
    for key in ("episode_success", "final_success"):
        count = sum(r[key].lower() == "true" for r in complete)
        if complete:
            print(f"{key} {count}/{len(complete)} ({count/len(complete):.1%}) among complete runs")


if __name__ == "__main__":
    progress(Path(__file__).resolve().parents[1], *sys.argv[1:])
