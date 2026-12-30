#!/usr/bin/env python3
"""Replay recorded libfranka states. No Robot, ROS or gripper connection."""
import argparse
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src"), str(ROOT)]
from panda_deployment.control_protocol import finite_vector, unit_quaternion
from maintenance.episode_reset import RESET_ORIENTATION_TOLERANCE_RAD, ResetPlan, ResetState
from panda_deployment.franky_motion import Limits, check_state, commanded_pose, orientation_error, planner_start
from panda_deployment.franky_readonly import FrankyReadOnlyBackend, FrankyStateReadError


def preview(lines, config, limits, gpo=None, timestamp_ns=None):
    data = json.loads(config.read_text())
    target = finite_vector(data["initial_ee_position_base_m"], 3, "home")
    held = unit_quaternion(data["ee_quaternion_base_xyzw"], "home orientation")
    blockers = []
    result = dict(execution_disabled=True, target_base_m=target, blockers=blockers,
                  route_validated=False, segments=[])
    try:
        plan = ResetPlan.load(config, limits)
    except (ValueError, KeyError, TypeError) as exc:
        blockers.append(f"reset config: {exc}")
        plan = None
    active = plan.limits_for_reset(limits) if plan else limits
    result.update(workspace_source="reset" if plan and plan.workspace else "task",
                  workspace_min=active.workspace_min, workspace_max=active.workspace_max)
    if not active.contains(target):
        blockers.append("home outside displayed workspace")

    backend = FrankyReadOnlyBackend(lambda: record, source="libfranka_echo")
    previous = None
    count = 0
    done = False
    for line in lines:
        if not line.strip():
            continue
        if done:
            raise ValueError("unexpected data after Done.")
        if line.strip() == "Done.":
            done = True
            continue
        record = json.loads(line)
        sample = backend.read_state()
        raw = SimpleNamespace(**record)
        commanded, orientation = commanded_pose(raw)
        for check in (lambda: check_state(sample, raw, previous, active),
                      lambda: planner_start(raw, sample)):
            try:
                check()
            except (ValueError, RuntimeError) as exc:
                if str(exc) not in blockers:
                    blockers.append(str(exc))
        if not active.contains(commanded) and "command outside displayed workspace" not in blockers:
            blockers.append("command outside displayed workspace")
        previous = sample
        count += 1
    if count < 2:
        raise ValueError("need at least two recorded samples")
    gap = orientation_error(orientation, held)
    if gap > RESET_ORIENTATION_TOLERANCE_RAD:
        blockers.append("commanded orientation differs from held Home orientation")
    result.update(samples=count, measured_base_m=sample.ee_position_base_m, commanded_base_m=commanded,
                  distance_m=math.dist(sample.ee_position_base_m, target),
                  measured_to_command_deg=math.degrees(orientation_error(sample.ee_quaternion_base_xyzw, orientation)),
                  measured_to_home_deg=math.degrees(orientation_error(sample.ee_quaternion_base_xyzw, held)),
                  command_to_home_deg=math.degrees(gap))
    if blockers:
        return result
    try:
        if plan.dynamic is None:
            result["segments"] = plan.validate(sample.ee_position_base_m, commanded, orientation, limits)
        else:
            if type(gpo) is not int or not 0 <= gpo <= 255:
                raise ValueError("dynamic validator requires matching recorded Robotiq gPO (0..255)")
            if type(timestamp_ns) is not int or timestamp_ns <= 0:
                raise ValueError("dynamic validator requires the recorded final sample Unix timestamp in ns")
            state = ResetState(sample.ee_position_base_m, commanded, sample.ee_quaternion_base_xyzw,
                               orientation, sample.joint_positions_rad, gpo, timestamp_ns)
            _, segments, _, _ = plan.prepare_dynamic(state, limits, lambda: None)
            result.update(segments=segments, route_validated=True)
    except (ValueError, RuntimeError) as exc:
        blockers.append(str(exc))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--echo", type=Path, required=True, help="raw high precision echo JSON lines")
    parser.add_argument("--config", type=Path, required=True, help="trusted local episode reset configuration")
    parser.add_argument("--limits", type=Path, required=True)
    parser.add_argument("--recorded-gpo", type=int)
    parser.add_argument("--recorded-unix-ns", type=int)
    args = parser.parse_args()
    try:
        with args.echo.open() as lines:
            result = preview(lines, args.config, Limits.load(args.limits), args.recorded_gpo, args.recorded_unix_ns)
    except (ValueError, KeyError, TypeError, OSError, FrankyStateReadError) as exc:
        parser.error(str(exc.__cause__ or exc))
    print(json.dumps(result, indent=2, allow_nan=False))
    return int(bool(result["blockers"]))


if __name__ == "__main__":
    sys.exit(main())
