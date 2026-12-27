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
from panda_deployment.cartesian_home import HOME, LAB_TASK_START, check_pose, home_orientation, needs_wrist
from panda_deployment.controller import Controller, ExecutionMode, load_lab_controller
from panda_deployment.franky_motion import check_motion_safety, orientation_error, planner_at_rest, stationary_issue
from panda_deployment.franky_sdk import check_sdk
from panda_deployment.task_wrist import WristTransfer


def inspect_states(task, data):
    info = summarize(data)
    rows = [json.loads(line) for line in data.splitlines() if line.strip() not in (b"", b"Done.")]
    problems = []
    if info["span_ms"] != 100:
        gaps = [(i, b["time"] - a["time"]) for i, (a, b) in enumerate(zip(rows, rows[1:]))
                if b["time"] - a["time"] != 1]
        problems.append(f"span_ms={info['span_ms']} expected=100 gaps_after_index_ms={gaps}")
    invalid = {k: n for k, n in info["invalid_bottom_rows"].items() if n}
    if invalid:
        problems.append(f"invalid_bottom_rows={invalid}")
    if problems:
        raise ValueError(" | ".join(problems))
    adapter, limits = load_lab_controller(task, None)
    source = SimpleNamespace()
    controller = Controller(None, source, limits, None, mode=ExecutionMode.STATE_ONLY)
    target = home_orientation(limits)
    for i, row in enumerate(rows):
        if row["current_errors"] or row["robot_mode"] != "Idle" or any(
                any(row[k]) for k in info["flagged_samples"]):
            raise ValueError(f"sample {i}: mode, error, contact or collision")
        if stationary_issue(row["dq"]) or stationary_issue(row["dq_d"]):
            raise ValueError(f"sample {i}: joint motion")
        # Use the Home supervisor cadence for finite differences, not 1 ms.
        if i % 20:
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
        cmd, quat = check_pose(sample, raw, limits, LAB_TASK_START)
        if not planner_at_rest(raw, sample):
            raise RuntimeError("planner not stationary")
    at_home = LAB_TASK_START.at_home(sample, cmd, quat, expected_xyzw=target)
    delta = None
    if not at_home and needs_wrist(sample, quat, target):
        plan = WristTransfer.plan(sample, raw, cmd, quat, target, LAB_TASK_START)
        delta = math.degrees(plan.end[6] - plan.start[6])
    return dict(info, task=task, policy=adapter.policy_task, controller_status=controller.status,
                controller_samples=controller.sequence, task_home=at_home,
                home_distance_mm=1000 * math.dist(sample.ee_position_base_m, HOME),
                orientation_error_deg=math.degrees(orientation_error(sample.ee_quaternion_base_xyzw, target)),
                home_action="none" if at_home else ("wrist" if delta is not None else "home"),
                preview_j7_delta_deg=delta, gripper_checked=False, route_checked=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--read")
    mode.add_argument("--replay", type=Path)
    args = parser.parse_args()
    if args.read is not None:
        load_lab_controller(args.task, None)
        if not check_sdk()["matches_target_python_abi_and_versions"]:
            raise RuntimeError("project SDK mismatch")
        data = capture(args.read, Path.home() / "Downloads/panda-state-review.pyz")
        path = ROOT / "outputs" / f"controller_state_{time.time_ns()}.jsonl"
        path.parent.mkdir(exist_ok=True)
        with path.open("xb") as stream:
            stream.write(data)
        print("Saved", path)
    else:
        data = args.replay.read_bytes()
    print(json.dumps(dict(inspect_states(args.task, data), source="capture" if args.read else "replay"),
                     indent=2, allow_nan=False))


if __name__ == "__main__":
    try:
        main()
    except (OSError, KeyError, ValueError, RuntimeError, TypeError, subprocess.SubprocessError,
            zipfile.BadZipFile) as exc:
        sys.exit(f"State test failed: {exc}")
