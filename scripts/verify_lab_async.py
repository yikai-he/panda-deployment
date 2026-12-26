"""Inject simulated tracking loss and slow re-registration without GPU, ROS or robot."""
import argparse
import json
from pathlib import Path
import sys
import tempfile
import time

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from panda_deployment.lab_async import run_live
from panda_deployment.lab_episode import Decisions
from panda_deployment.lab_policy import LabPolicy
from panda_deployment.perception.sources import LiveFrameSource
from panda_deployment.perception.interfaces import RGBDFrame, ObjectPoseEstimate, TrackingStatus


class Camera:
    def start(self):
        self.n = 0

    def stop(self):
        pass

    def read(self, timeout_s):
        time.sleep(1 / 30)
        self.n += 1
        return RGBDFrame(np.zeros((2, 2, 3), np.uint8), np.ones((2, 2), np.float32),
                         np.eye(3), self.n, time.monotonic_ns(), "simulated")


class SyntheticTracker:
    def __init__(self, delay):
        self.delay = delay
        self.n = 0

    def process_frame(self, frame):
        self.n += 1
        status = {1: TrackingStatus.REGISTERED, 16: TrackingStatus.TRACKING_FAILED,
                  17: TrackingStatus.REREGISTERED}.get(self.n, TrackingStatus.TRACKED)
        time.sleep(self.delay if self.n == 17 else .015)
        valid = self.n != 16
        pose = np.eye(4)
        pose[:3, 3] = [.5, 0, 1]
        return {"cube": ObjectPoseEstimate("cube", frame.timestamp_ns, frame.frame_id,
                                           pose if valid else None, valid, status, frame.frame_number)}


def verify(output, delay_ms):
    output.mkdir(parents=True, exist_ok=False)
    with tempfile.TemporaryDirectory() as folder:
        site, ep = Path(folder) / "site", Path(folder) / "ep"
        camera = np.eye(4)
        camera[2, 3] = -.98
        site.write_text(json.dumps(dict(status="calibrated", reference="synthetic", camera_frame="simulated",
                                        T_base_camera=camera.tolist())))
        ep.write_text(json.dumps(dict(task="push_cube", goal_world_m="auto", ipc_directory="unused",
                                      tcp_offset_ee_m=[0, 0, -.07])))
        decisions = Decisions("push_cube", ep, site, None, preview=LabPolicy("push_cube", mock=True))
        decisions.reader.sample = lambda stamp: (dict(
            reader_session_id="synthetic", robot_state_receive_monotonic_ns=stamp,
            tcp_position_base_m=[.4, 0, .1], gripper_width_m=0, gripper_opening_ratio=0,
            failure_code=None), None)
        with LiveFrameSource(Camera()) as frames:
            summary = run_live(frames, lambda: SyntheticTracker(delay_ms / 1000), decisions, output, 40)
    summary.update(synthetic=True, injected_delay_ms=delay_ms, task="push_cube", source="mock")
    (output / "episode.json").write_text(json.dumps(summary, indent=2) + "\n")
    rows = list(map(json.loads, (output / "frames.jsonl").read_text().splitlines()))
    valid = [r for r in rows if "preview" in r]
    if (not valid or any(r["age_ms"] > 200 or r["scheduler"] != "tracking" for r in valid)
            or len({r["frame_number"] for r in valid}) != len(valid)
            or not any(r["frame_number"] > 17 for r in valid)):
        raise RuntimeError("Missing recovery, repeated frame or stale observation")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--delay-ms", type=int, default=800)
    args = parser.parse_args()
    if args.delay_ms < 0:
        parser.error("Delay must be non-negative")
    verify(args.output, args.delay_ms)
