#!/usr/bin/env python3
"""Preview or explicitly run one supervised Panda EE translation in Robot Base."""

import argparse
import json
import math
import os
import sys
import time
from dataclasses import asdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from panda_deployment.control_protocol import ROBOT_BASE
from panda_deployment.diagnostics import configuration_summary
from panda_deployment.franky_motion import (
    Limits, MIN_OBSERVED_M, ORIENTATION_TOLERANCE_RAD, POLL_S, check_motion_safety, check_sample_timing, check_state,
    landing_tolerance_m, cartesian_motion, open_robot, orientation_error, plan, planner_start, stop_motion,
)

def run_once(sdk, robot, limits, expected_start, delta_mm, emit):
    from panda_deployment.franky_readonly import FrankyReadOnlyBackend

    raw = None

    def read_native():
        nonlocal raw
        raw = robot.state
        return raw

    reader = FrankyReadOnlyBackend(read_native)
    first = reader.read_state()
    check_state(first, raw, None, limits)
    time.sleep(POLL_S)
    before = reader.read_state()
    check_state(before, raw, first, limits)
    actual = before.ee_position_base_m
    if math.dist(actual, expected_start) > limits.preview_tolerance:
        raise RuntimeError("live EE is outside the previewed start tolerance")
    commanded, orientation = planner_start(raw, before)
    target = plan(actual, delta_mm, limits, commanded=commanded)
    motion = cartesian_motion(sdk, target, orientation, limits.dynamics, hold=False)
    emit("before", state=asdict(before), commanded_start_base_m=commanded,
         initial_ee_gap_mm=1000 * math.dist(actual, commanded), target_ee_position_base_m=target)
    requested = tuple(value / 1000 for value in delta_mm)
    distance = math.hypot(*requested)
    direction = tuple(value / distance for value in requested)
    deadline = time.monotonic() + limits.timeout
    previous = before
    joined = False
    check_sample_timing(before, None, limits)
    try:
        robot.move(motion, asynchronous=True)
        while True:
            time.sleep(POLL_S)
            if time.monotonic() >= deadline:
                break
            if not joined:
                try:
                    joined = robot.poll_motion()
                except Exception as exc:
                    # A stored SDK exception is rethrown after joining the control thread.
                    joined = True
                    emit("sdk_motion_error", error=repr(exc))
                    raise
            sample = reader.read_state()
            check_sample_timing(sample, previous, limits)
            check_motion_safety(sample, raw, limits, active=True)
            displacement = tuple(p - start for p, start in zip(sample.ee_position_base_m, actual))
            if math.hypot(*displacement) > limits.motion_displacement_limit_m:
                raise RuntimeError("measured EE displacement exceeded the step limit")
            if orientation_error(sample.ee_quaternion_base_xyzw,
                                 before.ee_quaternion_base_xyzw) > ORIENTATION_TOLERANCE_RAD:
                raise RuntimeError("EE orientation changed during the translation")
            if time.monotonic() >= deadline:
                break
            if joined and sample.robot_mode == "Idle":
                progress = sum(value * axis for value, axis in zip(displacement, direction))
                sideways = math.hypot(*(value - progress * axis for value, axis in zip(displacement, direction)))
                emit("after", state=asdict(sample),
                     displacement_base_mm=tuple(1000 * value for value in displacement),
                     endpoint_error_mm=1000 * math.dist(sample.ee_position_base_m, target))
                if progress < max(MIN_OBSERVED_M, distance / 4, sideways):
                    raise RuntimeError("motion did not produce a clear displacement in the requested direction")
                if (not limits.single_axis
                        and math.dist(displacement, requested) > landing_tolerance_m(distance)):
                    raise RuntimeError("measured translation did not match the requested displacement")
                return
            previous = sample
        raise RuntimeError("Idle confirmation timed out after SDK completion" if joined else "motion completion timed out")
    except BaseException:
        if not joined:
            stop_motion(robot, emit, sdk=sdk)
        raise


def main(argv=None, *, first_move=False):
    name = "panda_first_move" if first_move else "panda_cartesian_move"
    description = "Preview or run one supervised Panda EE translation in Robot Base."
    if first_move:
        description = "Run the guarded first-motion diagnostic, limited to 2 mm along one base axis."
    parser = argparse.ArgumentParser(prog=name, description=description)
    parser.add_argument("--limits", required=True, type=Path, help="site-approved private JSON")
    parser.add_argument("--start-base-m", required=True, nargs=3, type=float, metavar="M",
                        help="independently verified expected EE position for the preview")
    parser.add_argument("--delta-mm", required=True, nargs=3, type=float, metavar="MM",
                        help="Robot Base XYZ delta in mm" + ("; one axis only" if first_move else ""))
    parser.add_argument("--execute", action="store_true", help="send exactly one command on the control PC")
    parser.add_argument("--confirm-fci-and-collision-settings", action="store_true",
                        help="operator has verified exclusive FCI and unchanged uniform collision limits")
    parser.add_argument("--log", type=Path, help="new private JSONL file required for execution")
    args = parser.parse_args(argv)
    try:
        limits = Limits.load(args.limits, first_move=first_move)
        mode = name if args.execute else name + "_preview"
        print(json.dumps(configuration_summary(limits, mode), allow_nan=False), file=sys.stderr)
        target = plan(args.start_base_m, args.delta_mm, limits)
        if not args.execute:
            print(json.dumps({
                "event": "preview", "execution_disabled": True, "frame_id": ROBOT_BASE,
                "reference_start_base_m": args.start_base_m, "preview_target_base_m": target,
                "target_reference": "live_commanded_ee", "dynamics_factors": limits.dynamics_factors,
            }, allow_nan=False))
            return 0
        if not args.confirm_fci_and_collision_settings or args.log is None:
            raise ValueError("execution requires FCI and collision settings confirmation and a new log path")
        address = os.environ.get("PANDA_ROBOT_ADDRESS", "").strip()
        if not address:
            raise ValueError("set PANDA_ROBOT_ADDRESS locally")
        with os.fdopen(os.open(args.log, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "w") as log:
            def emit(event, **fields):
                print(json.dumps({"event": event, **fields}, allow_nan=False), file=log, flush=True)

            try:
                sdk, robot = open_robot(limits, address)
                run_once(sdk, robot, limits, args.start_base_m, args.delta_mm, emit)
            except BaseException as exc:
                emit("failed", error_type=type(exc).__name__)
                raise
            emit("completed")
        return 0
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print(f"{name}: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
