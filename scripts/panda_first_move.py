#!/usr/bin/env python3
"""Preview or explicitly run one supervised Panda EE translation in Robot Base."""

import argparse
import json
import math
import os
import sys
import time
import uuid
from dataclasses import asdict, dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from panda_deployment.control_protocol import ROBOT_BASE, RobotCommand, finite_number, finite_vector
from panda_deployment.panda_controller import SafetyLimits

MAX_STEP_M = 0.002
MAX_SPEED_M_S = 0.010
MAX_ACCEL_M_S2 = 0.050
MAX_JERK_M_S3 = 0.50
POLL_S = 0.020
MAX_SAMPLE_AGE_NS = 100_000_000
STOP_WAIT_S = 2.0
STATIONARY_JOINT_RAD_S = 0.005
ORIENTATION_TOLERANCE_RAD = math.radians(1)


@dataclass(frozen=True)
class CommissioningLimits:
    safety: SafetyLimits
    max_acceleration_m_s2: float
    max_jerk_m_s3: float
    motion_timeout_s: float
    position_tolerance_m: float
    existing_uniform_torque_threshold_nm: float
    existing_uniform_force_threshold_n: float

    @classmethod
    def load(cls, path):
        with path.open(encoding="utf-8") as file:
            config = json.load(file)
        if not isinstance(config, dict) or not isinstance(config.get("safety"), dict):
            raise ValueError("expected an object containing a safety object")
        return cls(**dict(config, safety=SafetyLimits(**config["safety"])))

    def __post_init__(self):
        if self.safety.max_speed_m_s > MAX_SPEED_M_S:
            raise ValueError("max_speed_m_s exceeds the commissioning ceiling")
        for field, cap in (
            ("max_acceleration_m_s2", MAX_ACCEL_M_S2),
            ("max_jerk_m_s3", MAX_JERK_M_S3),
            ("motion_timeout_s", 10),
            ("position_tolerance_m", MAX_STEP_M / 2),
            ("existing_uniform_torque_threshold_nm", math.inf),
            ("existing_uniform_force_threshold_n", math.inf),
        ):
            if not 0 < finite_number(getattr(self, field), field) <= cap:
                raise ValueError(f"{field} is outside the commissioning bounds")

    @property
    def dynamics_factors(self):
        # Conservative per-axis bounds from Franky v0.9.1 Robot; allow for a 3D norm.
        norm = math.sqrt(3)
        return (
            self.safety.max_speed_m_s / (1.7 * norm),
            self.max_acceleration_m_s2 / (13.0 * norm),
            self.max_jerk_m_s3 / (6500.0 * norm),
        )


def plan(position, delta_mm, limits):
    position = finite_vector(position, 3, "EE position in Robot Base")
    delta = tuple(value / 1000 for value in finite_vector(delta_mm, 3, "delta_mm"))
    step = math.hypot(*delta)
    if sum(value != 0 for value in delta) != 1:
        raise ValueError("specify one nonzero base axis")
    if not 0 < step <= min(MAX_STEP_M, limits.safety.max_step_m, limits.safety.max_tracking_error_m):
        raise ValueError("translation exceeds the single-step or tracking limit")
    if limits.position_tolerance_m >= step / 2:
        raise ValueError("position tolerance must be smaller than half the requested translation")
    target = tuple(start + change for start, change in zip(position, delta))
    if not limits.safety.contains(position) or not limits.safety.contains(target):
        raise ValueError("start or target is outside the approved workspace")
    return target


def check_state(sample, raw, previous, limits, *, active=False):
    age = min(limits.safety.max_state_age_ns, limits.safety.watchdog_timeout_ns, MAX_SAMPLE_AGE_NS)
    if time.monotonic_ns() - sample.host_observed_monotonic_ns > age:
        raise RuntimeError("robot state is stale")
    if sample.current_errors != () or sample.robot_mode not in (("Idle", "Move") if active else ("Idle",)):
        raise RuntimeError("robot mode or errors prevent this motion")
    for field, count in (("joint_contact", 7), ("cartesian_contact", 6),
                         ("joint_collision", 7), ("cartesian_collision", 6)):
        if any(finite_vector(getattr(raw, field, None), count, field)):
            raise RuntimeError(f"robot reported {field}")
    if not limits.safety.contains(sample.ee_position_base_m):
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
    if speed is not None and math.hypot(*speed.linear_m_s) > limits.safety.max_speed_m_s:
        raise RuntimeError("estimated linear speed exceeded the approved limit")
    if not active and max(map(abs, sample.joint_velocities_rad_s)) > STATIONARY_JOINT_RAD_S:
        raise RuntimeError("robot is not stationary")


def orientation_error(a, b):
    dot = sum(x * y for x, y in zip(a, b))
    return 2 * math.acos(min(1.0, abs(dot)))


def check_planner_start(raw, measured, limits):
    # Franky seeds the trajectory from the last commanded pose, twist and acceleration.
    import numpy as np
    from panda_deployment.perception.transforms import rotation_xyzw, validate_transform

    commanded = finite_vector(getattr(raw, "O_T_EE_c", None), 16, "O_T_EE_c")
    pose = validate_transform(np.asarray(commanded).reshape((4, 4), order="F"))
    if (math.dist(pose[:3, 3], measured.ee_position_base_m) > limits.position_tolerance_m
            or orientation_error(rotation_xyzw(pose[:3, :3]), measured.ee_quaternion_base_xyzw)
            > math.radians(0.1)):
        raise RuntimeError("Franky planner start pose disagrees with the measured EE pose")
    velocity = measured.commanded_cartesian_velocity_base
    acceleration = finite_vector(getattr(raw, "O_ddP_EE_c", None), 6, "O_ddP_EE_c")
    if (velocity is None or math.hypot(*velocity.linear_m_s) > 1e-6
            or math.hypot(*velocity.angular_rad_s) > 1e-6
            or math.hypot(*acceleration[:3]) > 1e-6
            or math.hypot(*acceleration[3:]) > 1e-6):
        raise RuntimeError("Franky planner start is not at rest")


def check_tracking(sample, start, command, limits):
    position = sample.ee_position_base_m
    goal = command.target_ee_position_base_m
    if math.dist(position, goal) > limits.safety.max_tracking_error_m:
        raise RuntimeError("tracking error exceeded the approved limit")
    closest = tuple(max(min(a, b), min(x, max(a, b))) for x, a, b in zip(position, start, goal))
    if math.dist(position, closest) > limits.position_tolerance_m:
        raise RuntimeError("actual EE left the approved short translation segment")
    if orientation_error(sample.ee_quaternion_base_xyzw, command.target_ee_quaternion_base_xyzw) > ORIENTATION_TOLERANCE_RAD:
        raise RuntimeError("EE orientation changed during the translation")


def make_motion(sdk, command, limits):
    target = sdk.Affine(translation=command.target_ee_position_base_m,
                        quaternion=command.target_ee_quaternion_base_xyzw)
    return sdk.CartesianMotion(
        target, sdk.ReferenceType.Absolute,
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
    print("panda_first_move: stop was not confirmed; use the site stop procedure", file=sys.stderr)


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
    if math.dist(before.ee_position_base_m, expected_start) > limits.position_tolerance_m:
        raise RuntimeError("live EE is outside the previewed start tolerance")
    if math.dist(before.ee_position_base_m, first.ee_position_base_m) > limits.position_tolerance_m:
        raise RuntimeError("EE drifted during the stationary check")
    check_planner_start(raw, before, limits)
    target = plan(before.ee_position_base_m, delta_mm, limits)
    command = RobotCommand(
        uuid.uuid4().hex, 1, time.time_ns(), limits.safety.max_command_validity_ns,
        target, before.ee_quaternion_base_xyzw,
    )
    motion = make_motion(sdk, command, limits)
    emit("before", state=asdict(before), command=asdict(command), dynamics_factors=limits.dynamics_factors)
    check_state(before, raw, first, limits)
    if not 0 <= time.time_ns() - command.timestamp_ns < command.valid_for_ns:
        raise RuntimeError("one-shot command expired before submission")

    deadline = time.monotonic() + limits.motion_timeout_s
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
            check_tracking(sample, before.ee_position_base_m, command, limits)
            if time.monotonic() >= deadline:
                raise RuntimeError("motion completion timed out")
            if joined:
                emit("after", state=asdict(sample))
                if math.dist(sample.ee_position_base_m, target) > limits.position_tolerance_m:
                    raise RuntimeError("motion ended outside the target tolerance")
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
        default_torque_threshold=limits.existing_uniform_torque_threshold_nm,
        default_force_threshold=limits.existing_uniform_force_threshold_n,
        realtime_config=franky.RealtimeConfig.Enforce,
    )


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--limits", required=True, type=Path, help="site-approved private JSON")
    parser.add_argument("--start-base-m", required=True, nargs=3, type=float, metavar="M",
                        help="independently verified expected EE position for the preview")
    parser.add_argument("--delta-mm", required=True, nargs=3, type=float, metavar="MM",
                        help="Robot Base XYZ delta in mm; one axis only")
    parser.add_argument("--execute", action="store_true", help="send exactly one command on the control PC")
    parser.add_argument("--confirm-fci-and-collision-settings", action="store_true",
                        help="operator has verified exclusive FCI and unchanged uniform collision limits")
    parser.add_argument("--log", type=Path, help="new private JSONL file required for execution")
    args = parser.parse_args(argv)
    try:
        limits = CommissioningLimits.load(args.limits)
        target = plan(args.start_base_m, args.delta_mm, limits)
        if not args.execute:
            print(json.dumps({
                "event": "preview", "execution_disabled": True, "frame_id": ROBOT_BASE,
                "reference_start_base_m": args.start_base_m, "target_ee_position_base_m": target,
                "orientation": "hold_live_ee_xyzw", "dynamics_factors": limits.dynamics_factors,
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
        print(f"panda_first_move: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
