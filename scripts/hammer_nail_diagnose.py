"""Read-only Hammer nail calibration diagnostics. No ROS, policy or robot connection."""
import argparse
from itertools import islice
import json
from pathlib import Path
import sys
import time

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from panda_deployment.lab_site import validate_camera
from panda_deployment.lab_tasks import ROOT
from panda_deployment.perception.lab_pipeline import InstanceMask, LAB_MASK, resources
from panda_deployment.perception.nail_axis import AutoNailAxis, NailTracker
from panda_deployment.perception.nail_diagnostics import NailDiagnostics, summarize
from panda_deployment.perception.sources import LiveFrameSource
from panda_deployment.perception.task_observation import TaskObservationBuilder


def capture(output, count):
    from ultralytics import YOLO

    live = yaml.safe_load((ROOT / "configs/local/camera.yaml").read_text())["live"]
    calibration = yaml.safe_load((ROOT / "configs/local/calibration.yaml").read_text())
    axis = AutoNailAxis(TaskObservationBuilder("hammer", calibration, [0., 0., 0.]))
    if live["camera"].get("frame_id") != axis.camera:
        raise ValueError("Camera and calibration frames differ")
    cfg, targets = resources("hammer", ROOT / "configs/lab_perception.yaml")
    _, checkpoint, label = targets["nail_disk"]
    detector = InstanceMask(YOLO(str(checkpoint)), label, cfg["device"], cfg["confidence"],
                            LAB_MASK, nms_iou=cfg["objects"]["nail_disk"].get("nms_iou", .70))
    tracker = NailTracker(detector, axis, NailDiagnostics(output))
    timeout = float(live.get("source", {}).get("no_frame_timeout_s", 10.))
    with LiveFrameSource(validate_camera(live["camera"]), no_frame_timeout_s=timeout) as frames:
        for frame in islice(frames, count):
            tracker.process_frame(frame)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report", type=Path, help="Existing experiment directory, no camera required")
    parser.add_argument("--frames", type=int, default=120)
    args = parser.parse_args()
    output = args.report
    if output is None:
        if args.frames < 1:
            parser.error("--frames must be positive")
        output = ROOT / "outputs" / f"hammer_nail_{time.time_ns()}"
        output.mkdir(parents=True)
        print("Output", output, flush=True)
        capture(output, args.frames)
    directory = output / "nail_diagnostics"
    if not (directory / "fit.jsonl").is_file():
        parser.error(f"No measured nail fit log in {directory}. Collect a new diagnostic run.")
    report = json.dumps(summarize(directory), indent=2)
    if args.report is None:
        (directory / "summary.json").write_text(report + "\n")
    print(report)


if __name__ == "__main__":
    main()
