"""Capture the disarmed window setup, then infer locally after the camera closes."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from scripts.lab_perception import run_perception
from panda_deployment.experiment_log import write_json
from panda_deployment.lab_policy import LabPolicy
from panda_deployment.lab_tasks import bundled_checkpoint, WINDOW_TASKS, ROOT, task_path
from panda_deployment.window_fixture import first_prediction


def review(output, task="window_close"):
    model = LabPolicy(task, checkpoint=ROOT / bundled_checkpoint(task))
    run_perception(task, episode=task_path(task), output=output, setup_only=True,
                   live=ROOT / "configs/local/camera.yaml", visualize=True)
    setup = json.loads((output / "setup.json").read_text())
    report = first_prediction(setup, model)
    write_json(output / "review.json", report)
    print("READ ONLY. First approach action only. No requests sent.")
    print(json.dumps(report, indent=2, allow_nan=False))
    return 0 if setup["setup_valid"] else 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--task", choices=WINDOW_TASKS, default="window_close")
    args = parser.parse_args()
    sys.exit(review(args.output, args.task))
