#!/usr/bin/env python3
"""Preview or explicitly run one supervised Panda EE translation in Robot Base."""

import argparse
import json
import math
import os
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from panda_deployment.control_protocol import ROBOT_BASE, finite_number, finite_vector, positive_int

FIRST_MOVE_MAX_STEP_M = 0.002
MAX_SPEED_M_S = 0.005
MAX_ACCEL_M_S2 = 0.025
MAX_JERK_M_S3 = 0.25
FIRST_MOVE_TIMEOUT_S = 5.0
MANUAL_TIMEOUT_S = 60.0
PREVIEW_TOLERANCE_M = 0.00025
MIN_OBSERVED_M = 0.0001
POLL_S = 0.020
MAX_SAMPLE_AGE_NS = 100_000_000
STOP_WAIT_S = 2.0
STATIONARY_JOINT_RAD_S = 0.005
ORIENTATION_TOLERANCE_RAD = math.radians(1)


def capped(value, upper, name):
    value = finite_number(value, name)
    if value <= 0:
        raise ValueError(f"{name} must be positive")
    return min(value, upper)


@dataclass(frozen=True)
class Limits:
    workspace_min: tuple
    workspace_max: tuple
    torque_threshold: float
    force_threshold: float
    max_step: float
    max_speed: float
    dynamics_factors: tuple
    timeout: float
    state_age_ns: int
    preview_tolerance: float
    single_axis: bool

    @classmethod
    def load(cls, path, *, first_move=False):
        with path.open(encoding="utf-8") as file:
            config = json.load(file)
        if not isinstance(config, dict):
            raise ValueError("expected a limits object")
        safety = config.get("safety", config)
        low = finite_vector(safety["workspace_min_base_m"], 3, "workspace_min_base_m")
        high = finite_vector(safety["workspace_max_base_m"], 3, "workspace_max_base_m")
        if any(a >= b for a, b in zip(low, high)):
            raise ValueError("workspace minimum must be below maximum on every axis")
        torque = capped(config["existing_uniform_torque_threshold_nm"], math.inf, "torque threshold")
        force = capped(config["existing_uniform_force_threshold_n"], math.inf, "force threshold")
        if first_move:
            step = capped(safety.get("max_step_m", FIRST_MOVE_MAX_STEP_M), FIRST_MOVE_MAX_STEP_M, "max_step_m")
            timeout = capped(config.get("motion_timeout_s", FIRST_MOVE_TIMEOUT_S), FIRST_MOVE_TIMEOUT_S, "motion timeout")
        else:
            step = capped(safety["max_step_m"], math.inf, "max_step_m")
            timeout = capped(config.get("motion_timeout_s", MANUAL_TIMEOUT_S), math.inf, "motion timeout")
        speed = capped(safety.get("max_speed_m_s", MAX_SPEED_M_S), MAX_SPEED_M_S, "max_speed_m_s")
        accel = capped(config.get("max_acceleration_m_s2", MAX_ACCEL_M_S2), MAX_ACCEL_M_S2, "acceleration")
        jerk = capped(config.get("max_jerk_m_s3", MAX_JERK_M_S3), MAX_JERK_M_S3, "jerk")
        preview = capped(config.get("position_tolerance_m", PREVIEW_TOLERANCE_M),
                         PREVIEW_TOLERANCE_M, "preview tolerance")
        state_age = min(MAX_SAMPLE_AGE_NS, *(
            positive_int(safety.get(field, MAX_SAMPLE_AGE_NS), field)
            for field in ("max_state_age_ns", "watchdog_timeout_ns")
        ))
        # Bound the vector norm using v0.9.1's per-axis reference limits.
        factors = tuple(value / (bound * math.sqrt(3)) for value, bound in
                        zip((speed, accel, jerk), (1.7, 13.0, 6500.0)))
        return cls(low, high, torque, force, step, speed, factors, timeout, state_age, preview, first_move)

    def contains(self, point):
        return all(a <= value <= b for value, a, b in zip(point, self.workspace_min, self.workspace_max))


def plan(actual, delta_mm, limits, commanded=None):
    actual = finite_vector(actual, 3, "EE position in Robot Base")
    delta = tuple(value / 1000 for value in finite_vector(delta_mm, 3, "delta_mm"))
    step = math.hypot(*delta)
    if step == 0:
        raise ValueError("specify a nonzero Robot Base translation")
    if limits.single_axis and sum(value != 0 for value in delta) != 1:
        raise ValueError("specify one nonzero base axis")
    # Keep both the initial gap and the requested movement within one budget.
    commanded = actual if commanded is None else commanded
    gap = math.dist(actual, commanded)
    if step + gap > limits.max_step:
        raise ValueError("initial EE gap plus requested translation exceeds the step limit")
    target = tuple(start + change for start, change in zip(commanded, delta))
    measured_target = tuple(start + change for start, change in zip(actual, delta))
    if not all(limits.contains(p) for p in (actual, commanded, target, measured_target)):
        raise ValueError("measured or commanded segment is outside the approved workspace")
    return target


def check_state(sample, raw, previous, limits, *, active=False):
    age = limits.state_age_ns
    if time.monotonic_ns() - sample.host_observed_monotonic_ns > age:
        raise RuntimeError("robot state is stale")
    if sample.current_errors != () or sample.robot_mode not in (("Idle", "Move") if active else ("Idle",)):
        raise RuntimeError("robot mode or errors prevent this motion")
    for field, count in (("joint_contact", 7), ("cartesian_contact", 6),
                         ("joint_collision", 7), ("cartesian_collision", 6)):
        if any(finite_vector(getattr(raw, field, None), count, field)):
            raise RuntimeError(f"robot reported {field}")
    if not limits.contains(sample.ee_position_base_m):
        raise RuntimeError("actual EE is outside the approved workspace")
    if sample.robot_time_ms is None:
        raise RuntimeError("robot timestamp is unavailable")
    if previous is not None and (
        sample.robot_time_ms <= previous.robot_time_ms
        or sample.host_observed_monotonic_ns - previous.host_observed_monotonic_ns > age
        or sample.robot_time_ms - previous.robot_time_ms > age / 1e6
    ):
        raise RuntimeError("robot samples stopped advancing or arrived too far apart")
    speed = sample.estimated_cartesian_velocity_base
    if previous is not None and speed is None:
        raise RuntimeError("Cartesian velocity estimate unavailable")
    if speed is not None and math.hypot(*speed.linear_m_s) > limits.max_speed:
        raise RuntimeError("estimated linear speed exceeded the approved limit")
    if not active and max(map(abs, sample.joint_velocities_rad_s)) > STATIONARY_JOINT_RAD_S:
        raise RuntimeError("robot is not stationary")


def orientation_error(a, b):
    dot = sum(x * y for x, y in zip(a, b))
    return 2 * math.acos(min(1.0, abs(dot)))


def planner_start(raw, measured):
    import numpy as np
    from panda_deployment.perception.transforms import rotation_xyzw, validate_transform

    commanded = finite_vector(getattr(raw, "O_T_EE_c", None), 16, "O_T_EE_c")
    pose = validate_transform(np.asarray(commanded).reshape((4, 4), order="F"))
    orientation = tuple(rotation_xyzw(pose[:3, :3]).tolist())
    if orientation_error(orientation, measured.ee_quaternion_base_xyzw) > ORIENTATION_TOLERANCE_RAD:
        raise RuntimeError("commanded and measured EE orientations disagree")
    velocity = measured.commanded_cartesian_velocity_base
    acceleration = finite_vector(getattr(raw, "O_ddP_EE_c", None), 6, "O_ddP_EE_c")
    if (velocity is None or math.hypot(*velocity.linear_m_s) > 1e-6
            or math.hypot(*velocity.angular_rad_s) > 1e-6
            or math.hypot(*acceleration[:3]) > 1e-6
            or math.hypot(*acceleration[3:]) > 1e-6):
        raise RuntimeError("Franky planner start is not at rest")
    return tuple(pose[:3, 3].tolist()), orientation


def make_motion(sdk, target, orientation, limits):
    # The SDK's Relative mode uses EE axes. The CLI uses Robot Base axes.
    return sdk.CartesianMotion(
        sdk.Affine(translation=target, quaternion=orientation), sdk.ReferenceType.Absolute,
        relative_dynamics_factor=sdk.RelativeDynamicsFactor(*limits.dynamics_factors),
        return_when_finished=True,
    )


def stop_motion(robot, emit):
    # libfranka StopMove preempts the control loop and may yield a ControlException.
    for attempt in (1, 2):
        stop_error = join_error = None
        joined = False
        try:
            robot.stop()
        except Exception as exc:
            stop_error = type(exc).__name__
        try:
            joined = robot.join_motion(timeout=STOP_WAIT_S)
        except Exception as exc:
            join_error = type(exc).__name__
        try:
            emit("stop_attempt", attempt=attempt, stop_error=stop_error,
                 joined=joined, join_error=join_error)
        except OSError:
            # Finalization must continue even if the private audit log fails.
            pass
        if joined:
            return
        if join_error is not None:
            # A preempted control thread can exit by throwing; check its terminal state.
            try:
                if robot.poll_motion():
                    return
            except Exception:
                pass
    print("Panda Cartesian motion: stop was not confirmed; use the site stop procedure", file=sys.stderr)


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
    motion = make_motion(sdk, target, orientation, limits)
    emit("before", state=asdict(before), commanded_start_base_m=commanded,
         initial_ee_gap_mm=1000 * math.dist(actual, commanded), target_ee_position_base_m=target)
    check_state(before, raw, first, limits)
    requested = tuple(value / 1000 for value in delta_mm)
    distance = math.hypot(*requested)
    direction = tuple(value / distance for value in requested)
    deadline = time.monotonic() + limits.timeout
    previous = before
    joined = False
    try:
        robot.move(motion, asynchronous=True)
        while True:
            time.sleep(POLL_S)
            if time.monotonic() >= deadline:
                raise RuntimeError("motion completion timed out")
            joined = robot.poll_motion()
            sample = reader.read_state()
            check_state(sample, raw, previous, limits, active=not joined)
            displacement = tuple(p - start for p, start in zip(sample.ee_position_base_m, actual))
            if math.hypot(*displacement) > limits.max_step:
                raise RuntimeError("measured EE displacement exceeded the step limit")
            if orientation_error(sample.ee_quaternion_base_xyzw,
                                 before.ee_quaternion_base_xyzw) > ORIENTATION_TOLERANCE_RAD:
                raise RuntimeError("EE orientation changed during the translation")
            if time.monotonic() >= deadline:
                raise RuntimeError("motion completion timed out")
            if joined:
                progress = sum(value * axis for value, axis in zip(displacement, direction))
                sideways = math.hypot(*(value - progress * axis for value, axis in zip(displacement, direction)))
                emit("after", state=asdict(sample),
                     displacement_base_mm=tuple(1000 * value for value in displacement),
                     endpoint_error_mm=1000 * math.dist(sample.ee_position_base_m, target))
                if progress < max(MIN_OBSERVED_M, distance / 4, sideways):
                    raise RuntimeError("motion did not produce a clear displacement in the requested direction")
                if (not limits.single_axis
                        and math.dist(displacement, requested) > max(0.001, 0.05 * distance)):
                    raise RuntimeError("measured translation did not match the requested displacement")
                return
            previous = sample
    except BaseException:
        if not joined:
            stop_motion(robot, emit)
        raise


def open_robot(limits, address):
    # Reuse the read-only version gate before any FCI connection.
    from check_franky_readonly import check_sdk

    if not check_sdk()["matches_target_python_abi_and_versions"]:
        raise RuntimeError("requires CPython 3.8, franky-panda 0.9.1 and libfranka 0.9.2")
    import franky

    return franky, franky.Robot(
        address,
        default_torque_threshold=limits.torque_threshold,
        default_force_threshold=limits.force_threshold,
        realtime_config=franky.RealtimeConfig.Enforce,
    )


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
