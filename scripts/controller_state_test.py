"""Bounded lab controller input test. No ROS, actuation SDK or motion interface."""
import argparse
import json
import math
from pathlib import Path
import subprocess
import sys
import time
from types import SimpleNamespace
import zipfile

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src"), str(ROOT)]
from panda_deployment.state_review import capture, summarize
from panda_deployment.cartesian_home import HOME, LAB_START_JOINT_RAD_S, LAB_TASK_START, check_pose, home_orientation, needs_wrist
from panda_deployment.controller import Controller, ExecutionMode, load_lab_controller
from panda_deployment.franky_motion import check_motion_safety, orientation_error, planner_at_rest, stationary_issue
from panda_deployment.franky_sdk import check_sdk
from panda_deployment.task_wrist import WristTransfer


def recording(data, *, live=False):
    info = summarize(data, live=live)
    rows = [json.loads(line) for line in data.splitlines() if line.strip() not in (b"", b"Done.")]
    gaps = [(i, b["time"] - a["time"]) for i, (a, b) in enumerate(zip(rows, rows[1:]))
            if b["time"] - a["time"] != 1]
    return info, rows, gaps


def diagnose_recording(task, data):
    """Report observed samples only. Never infer a trajectory across a gap."""
    import numpy as np
    from panda_deployment.perception.transforms import rotation_xyzw, validate_transform

    info, rows, gaps = recording(data)
    _, limits = load_lab_controller(task, None)
    target = home_orientation(limits)
    for i, row in enumerate(rows):
        for key in info["invalid_bottom_rows"]:
            try:
                validate_transform(np.asarray(row[key], dtype=float).reshape(4, 4, order="F"))
            except ValueError as exc:
                raise ValueError(f"sample {i}: {key}: {exc}") from exc
    last = rows[-1]
    poses = {}
    for key in ("O_T_EE", "O_T_EE_c"):
        transform = np.asarray(last[key], dtype=float).reshape(4, 4, order="F")
        quat = rotation_xyzw(transform[:3, :3])
        poses[key] = dict(home_distance_mm=1000 * math.dist(transform[:3, 3], HOME),
                          orientation_error_deg=math.degrees(orientation_error(quat, target)))
    return dict(info, source="offline_diagnostic", task=task, controller_checked=False,
                sampling_continuous=not gaps, gaps_after_index_ms=gaps,
                missing_ms=sum(dt - 1 for _, dt in gaps), last_poses=poses,
                last_q_rad=last["q"], last_q_d_rad=last["q_d"],
                peak_abs_measured_dq7_rad_s=max(abs(r["dq"][6]) for r in rows),
                peak_abs_desired_dq7_rad_s=max(abs(r["dq_d"][6]) for r in rows))


def inspect_states(task, data, *, live=False):
    info, rows, gaps = recording(data, live=live)
    invalid = {k: n for k, n in info["invalid_bottom_rows"].items() if n}
    if invalid:
        raise ValueError(f"invalid_bottom_rows={invalid}")
    route = LAB_TASK_START
    adapter, limits = load_lab_controller(task, None)
    source = SimpleNamespace()
    controller = Controller(None, source, limits, None, mode=ExecutionMode.STATE_ONLY)
    target = home_orientation(limits)
    # Estimate velocity over the full ten-frame window. Keep legacy replay cadence.
    stride = 9 if len(rows) == 10 else 20
    for i, row in enumerate(rows):
        if row["current_errors"] or row["robot_mode"] != "Idle" or any(
                any(row[k]) for k in info["flagged_samples"]):
            raise ValueError(f"sample {i}: mode, error, contact or collision")
        if any(stationary_issue(row[key], limit=LAB_START_JOINT_RAD_S) for key in ("dq", "dq_d")):
            raise ValueError(f"sample {i}: joint motion")
        if i % stride:
            continue
        raw = SimpleNamespace(**row)
        raw.time = SimpleNamespace(to_msec=lambda t=row["time"]: t)
        raw.robot_mode = SimpleNamespace(name=row["robot_mode"])
        source.state = raw
        controller.read()
        state = controller.state()
        if not state.valid or state.controller_status != "disarmed" or state.fault_reason:
            raise RuntimeError(f"sample {i}: invalid controller state")
        sample = controller.sample
        check_motion_safety(sample, raw, limits)
        cmd, quat = check_pose(sample, raw, limits, route)
        if not planner_at_rest(raw, sample):
            raise RuntimeError("planner not stationary")
    at_home = route.at_home(sample, cmd, quat, expected_xyzw=target)
    delta = None
    if not at_home and needs_wrist(sample, quat, target):
        plan = WristTransfer.plan(sample, raw, cmd, quat, target, route)
        delta = math.degrees(plan.end[6] - plan.start[6])
    return dict(info, sampling_continuous=not gaps, gaps_after_index_ms=gaps,
                missing_ms=sum(dt - 1 for _, dt in gaps), task=task, policy=adapter.policy_task, controller_status=controller.status,
                controller_samples=controller.sequence, task_home=at_home,
                home_distance_mm=1000 * math.dist(sample.ee_position_base_m, HOME),
                orientation_error_deg=math.degrees(orientation_error(sample.ee_quaternion_base_xyzw, target)),
                home_action="none" if at_home else ("wrist" if delta is not None else "home"),
                preview_j7_delta_deg=delta, wrist_factor=route.wrist_factor, gripper_checked=False, route_checked=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--read")
    mode.add_argument("--replay", type=Path)
    mode.add_argument("--diagnose", type=Path, help="offline pose and timing report only, no controller check")
    args = parser.parse_args()
    if args.diagnose is not None:
        report = diagnose_recording(args.task, args.diagnose.read_bytes())
        print(json.dumps(report, indent=2, allow_nan=False))
        return
    if args.read is not None:
        load_lab_controller(args.task, None)
        if not check_sdk()["matches_target_python_abi_and_versions"]:
            raise RuntimeError("project SDK mismatch")
        data = capture(args.read, ROOT / "scripts/panda-state-review.pyz")
        path = ROOT / "outputs" / f"controller_state_{time.time_ns()}.jsonl"
        path.parent.mkdir(exist_ok=True)
        with path.open("xb") as stream:
            stream.write(data)
        print("Saved", path)
    else:
        data = args.replay.read_bytes()
    print(json.dumps(dict(inspect_states(args.task, data, live=bool(args.read)), source="capture" if args.read else "replay"),
                     indent=2, allow_nan=False))


if __name__ == "__main__":
    try:
        main()
    except (OSError, KeyError, ValueError, RuntimeError, TypeError, subprocess.SubprocessError,
            zipfile.BadZipFile) as exc:
        sys.exit(f"State test failed: {exc}")
