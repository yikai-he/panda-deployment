"""4090 diagnostic only. Local by default, optional ROS preview without execution."""
import argparse
import json
import sys
import time
from collections import Counter
from contextlib import ExitStack
from itertools import islice
from pathlib import Path
import numpy as np
import yaml

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / "src"))
from panda_deployment.lab_episode import Episode
from panda_deployment.lab_tasks import bundled_checkpoint, CLOSED_OFFSET
from panda_deployment.perception.symmetry import BOX_ROTATIONS, upright_rotation
from panda_deployment.lab_site import site_environment
from panda_deployment.lab_policy import LabPolicy
from panda_deployment.action_adapter import LAB_WORLD_FROM_BASE
from panda_deployment.policy_state import RosPolicyState
from panda_deployment.robot_state import HARDWARE_STATE_TOPIC
from panda_deployment.perception.transforms import rotation_xyzw, validate_transform
from panda_deployment.franky_motion import Limits

W = np.array(LAB_WORLD_FROM_BASE, float)
FRAME = "l515_color_optical_frame"


def review(model, episode, pose, row, prev):
    world = W @ pose
    cur = np.zeros(18, np.float32)
    cur[:3] = row["tcp_world_m"]
    cur[3] = row["gripper_opening_ratio"]
    cur[4:7] = world[:3, 3]
    cur[7:11] = rotation_xyzw(world[:3, :3])
    obs = np.r_[cur, cur if prev is None else prev, np.zeros(3, np.float32)]
    episode.initialize(obs)
    goal = (np.linalg.inv(W) @ np.r_[episode.goal, 1])[:3]
    lo, hi = np.array(Limits.lab_reach().tcp_workspace)
    if not np.all((lo <= goal) & (goal <= hi)):
        raise ValueError("Diagnostic goal outside training TCP box")
    pred = model.predict(obs)
    a = np.asarray(pred["masked_action"])
    if not pred["execution_disabled"] or a.shape != (4,) or not np.isfinite(a).all() or a[3] != 1:
        raise ValueError("Invalid Reach preview")
    return cur, dict(cube_mm=pose[:3, 3]*1000, goal_mm=goal*1000,
                     tcp_mm=np.array(row["tcp_position_base_m"])*1000,
                     raw_action=a, raw_delta_mm=np.array(pred["requested_delta_base_m"])*1000)


def compare(model, episode, pose, row, prev):
    other = pose.copy()
    axes = W[:3, :3]
    reference = axes if prev is None else prev[2]
    selected = upright_rotation(axes @ pose[:3, :3], reference, BOX_ROTATIONS["cube"])
    other[:3, :3] = axes.T @ selected
    raw, result = review(model, episode, pose, row, None if prev is None else prev[0])
    alt, second = review(model, episode, other, row, None if prev is None else prev[1])
    result["upright_delta_mm"] = second["raw_delta_mm"]
    result["upright_action"] = second["raw_action"]
    result["raw_z_dot_up"] = float(pose[2, 2])
    result["upright_z_dot_up"] = float(other[2, 2])
    result["raw_world_xyzw"] = raw[7:11].tolist()
    result["upright_world_xyzw"] = alt[7:11].tolist()
    return (raw, alt, selected), result


def main():
    from panda_deployment.perception.lab_pipeline import LabPipeline
    from panda_deployment.perception.realsense import create_camera
    from panda_deployment.perception.sources import LiveFrameSource
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--state-dir", type=Path, help="Defaults to ROS_STATE_DIR in configs/local/lab.env")
    parser.add_argument("--controller-preview", action="store_true", help="Send 20 upright Reach previews, no execution")
    args = parser.parse_args()
    local = root / "configs/local"
    directory = args.state_dir or site_environment(local)["ROS_STATE_DIR"]
    cal = yaml.safe_load((local/"L515-table-review-01/color_plane_candidate.yaml").read_text())
    live = yaml.safe_load((local/"camera.yaml").read_text())["live"]
    cam = live["camera"]
    if cal["camera_frame"] != FRAME or cam["frame_id"] != FRAME or not cam.get("serial") or str(cam["serial"]) not in cal["reference"]:
        raise ValueError("Wrong camera or optical frame")
    T = validate_transform(np.array(cal["T_base_camera"], float))
    model = LabPolicy("reach", checkpoint=root / bundled_checkpoint("reach"))
    episode = Episode("reach", dict(goal_mode="auto", table_z_base_m=0., reach_height_m=.15), None)
    reader = RosPolicyState(dict(frame="robot_base", frame_validation_status="unverified",
        tcp_reference="ee_proxy", ipc_directory=str(directory),
        topic=HARDWARE_STATE_TOPIC, tcp_offset_ee_m=CLOSED_OFFSET,
        max_age_s=.1, max_receive_skew_s=.1), root, W)
    out = root/"outputs"/f"reach_diagnostic_{time.time_ns()}"
    out.mkdir(parents=True)
    print("READ ONLY | candidate extrinsic, estimated TCP, assumed surface z=0 |", out, flush=True)
    pipe = LabPipeline.build("reach", root/"configs/lab_perception.yaml", out)
    data, skips = [], Counter()
    i = 0
    prev = last = epoch = None
    receipts = []
    with ExitStack() as stack:
        if args.controller_preview:
            sys.path.insert(0, str(root))
            from tools.reach_preview_bridge import ros_channel, submit
            stream = stack.enter_context(ros_channel(Path(directory).resolve()))
            log = stack.enter_context((out/"receipts.jsonl").open("x"))
        frames = stack.enter_context(LiveFrameSource(create_camera(cam), no_frame_timeout_s=live["source"]["no_frame_timeout_s"]))
        for i, f in enumerate(islice(frames, 300), 1):
            p = pipe.process_frame(f).get("cube")
            t = f.acquisition_monotonic_ns
            if epoch is not None and f.stream_epoch != epoch:
                raise RuntimeError("Camera restarted")
            epoch = f.stream_epoch
            if f.frame_id != FRAME or t is None:
                raise RuntimeError("Missing frame identity or acquisition time")
            if not (p and p.valid and p.status.value == "tracked" and p.object_id == "cube"
                    and p.frame_id == FRAME and p.timestamp_ns == f.timestamp_ns
                    and p.source_frame_number == f.frame_number):
                skips["tracking"] += 1
                prev = None
            elif last is not None and t-last < 125_000_000:
                skips["rate_limit"] += 1
            elif not 0 <= time.monotonic_ns()-t <= 100_000_000:
                skips["old_camera"] += 1
                prev = None
            else:
                r, reset = reader.sample(t)
                if reset or r["failure_code"] or r["controller_status"] != "disarmed" or r["gripper_opening_ratio"] != 0:
                    raise RuntimeError(str((reset, r)))
                if last is not None and t-last > 250_000_000:
                    prev = None
                    skips["history_gap"] += 1
                pose = T @ validate_transform(np.array(p.T_frame_object, float))
                prev, result = compare(model, episode, pose, r, prev)
                if args.controller_preview:
                    if time.monotonic_ns() - min(t, r["robot_state_receive_monotonic_ns"]) > 100_000_000:
                        skips["expired_after_inference"] += 1
                        prev = None
                        continue
                    receipts.append(submit(stream, log, r, result, f.frame_number, t))
                last = t
                data.append(dict(**result, frame=int(f.frame_number), skew_ms=abs(r["state_perception_receive_skew_ms"]),
                                 state_age_ms=r["robot_state_age_ms"], acquisition_ns=t))
            if len(data) >= 20:
                break
    report = dict(execution_disabled=True, calibration_verified=False, tcp_estimated=True,
                  assumed_table_z_m=0., frames=i, samples=len(data), skips=dict(skips))
    if args.controller_preview:
        report.update(previews_accepted=len(receipts), clipped=sum(int(x[1]) for x in receipts),
                      max_round_trip_ms=max((x[0] for x in receipts), default=None), receipts=str(out/"receipts.jsonl"))
    if data:
        report["orientations"] = [dict(frame=d["frame"], raw_world_xyzw=d["raw_world_xyzw"],
                                      upright_world_xyzw=d["upright_world_xyzw"]) for d in data]
        for k in ("cube_mm", "goal_mm", "tcp_mm", "raw_action", "raw_delta_mm",
                  "upright_action", "upright_delta_mm", "raw_z_dot_up", "upright_z_dot_up"):
            v = np.array([d[k] for d in data])
            report[k] = dict(mean=v.mean(0).round(6).tolist(), std=v.std(0).round(6).tolist())
        for k in ("skew_ms", "state_age_ms"):
            report["max_"+k] = max(d[k] for d in data)
        if len(data)>1:
            report["mean_interval_ms"] = (data[-1]["acquisition_ns"]-data[0]["acquisition_ns"])/1e6/(len(data)-1)
    text = json.dumps(report, indent=2, allow_nan=False)
    (out/"review.json").write_text(text)
    report.pop("orientations", None)
    print(json.dumps(report, indent=2, allow_nan=False))
    if len(data)<20:
        raise SystemExit("Insufficient paired samples")


if __name__ == "__main__":
    main()
