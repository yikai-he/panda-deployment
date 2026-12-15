"""Shared Franky configuration and guarded Cartesian motion primitives."""

from __future__ import annotations

import json
import math
import sys
import time
from dataclasses import dataclass

from .control_protocol import finite_number, finite_vector, positive_int
from .franky_sdk import check_sdk

FIRST_MOVE_MAX_STEP_M = 0.002
DEFAULT_SPEED_M_S = 0.005
DEFAULT_ACCEL_M_S2 = 0.025
DEFAULT_JERK_M_S3 = 0.25
# Franky 0.9.1 CartesianWaypointMotion::getAbsoluteInputLimits(), per translation axis.
FRANKY_CARTESIAN_AXIS_LIMITS = (0.68, 1.6, 416.0)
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
    def load(cls, path, *, first_move=False, require_approved_dynamics=False):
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
        if not first_move and "approved_dynamics" in safety:
            approved = safety["approved_dynamics"]
            if not isinstance(approved, dict):
                raise ValueError("approved_dynamics must be an object")
            fields = ("max_speed_m_s", "max_acceleration_m_s2", "max_jerk_m_s3")
            speed, accel, jerk = (capped(approved.get(field), math.inf, f"approved_dynamics.{field}")
                                  for field in fields)
            reference = FRANKY_CARTESIAN_AXIS_LIMITS
        else:
            if require_approved_dynamics:
                raise ValueError("Reach execution requires explicit approved_dynamics in the hardware limits")
            speed = capped(safety.get("max_speed_m_s", DEFAULT_SPEED_M_S), DEFAULT_SPEED_M_S, "max_speed_m_s")
            accel = capped(config.get("max_acceleration_m_s2", DEFAULT_ACCEL_M_S2), DEFAULT_ACCEL_M_S2, "acceleration")
            jerk = capped(config.get("max_jerk_m_s3", DEFAULT_JERK_M_S3), DEFAULT_JERK_M_S3, "jerk")
            # Preserve the SDK factors used by existing configs and the first-motion diagnostic.
            reference = (1.7, 13.0, 6500.0)
        preview = capped(config.get("position_tolerance_m", PREVIEW_TOLERANCE_M),
                         PREVIEW_TOLERANCE_M, "preview tolerance")
        state_age = min(MAX_SAMPLE_AGE_NS, *(
            positive_int(safety.get(field, MAX_SAMPLE_AGE_NS), field)
            for field in ("max_state_age_ns", "watchdog_timeout_ns")
        ))
        # Convert each Cartesian norm budget to a uniform per-axis budget.
        factors = tuple(value / (bound * math.sqrt(3)) for value, bound in zip((speed, accel, jerk), reference))
        if any(not 0 < factor <= 1 for factor in factors):
            raise ValueError("Cartesian dynamics are outside Franky 0.9.1's relative factor range (0, 1]")
        return cls(low, high, torque, force, step, speed, factors, timeout, state_age, preview, first_move)

    def contains(self, point):
        return all(a <= value <= b for value, a, b in zip(point, self.workspace_min, self.workspace_max))

    @property
    def task_target_speed_m_s(self):
        return self.max_speed / math.sqrt(3)


def plan(actual, delta_mm, limits, commanded=None):
    actual = finite_vector(actual, 3, "EE position in Robot Base")
    delta = tuple(value / 1000 for value in finite_vector(delta_mm, 3, "delta_mm"))
    step = math.hypot(*delta)
    if step == 0:
        raise ValueError("specify a nonzero Robot Base translation")
    if limits.single_axis and sum(value != 0 for value in delta) != 1:
        raise ValueError("specify one nonzero base axis")
    commanded = actual if commanded is None else commanded
    target = tuple(start + change for start, change in zip(commanded, delta))
    check_translation(actual, commanded, target, limits, delta=delta)
    return target


def check_translation(actual, commanded, target, limits, *, delta=None, allow_zero=False, authorized_start=None):
    # A shared origin is already covered by the segment's step budget.
    if authorized_start is not None and (delta is not None or authorized_start != actual or authorized_start != commanded):
        if math.dist(authorized_start, target) > limits.max_step:
            raise ValueError("target_step_limit")
    if delta is None:
        delta = tuple(goal - start for goal, start in zip(target, commanded))
    # Keep both the initial gap and the requested movement within one budget.
    step = math.hypot(*delta)
    if step == 0 and not allow_zero:
        raise ValueError("specify a nonzero Robot Base translation")
    if step + math.dist(actual, commanded) > limits.max_step:
        raise ValueError("initial EE gap plus requested translation exceeds the step limit")
    measured_target = tuple(start + change for start, change in zip(actual, delta))
    if not all(limits.contains(p) for p in (actual, commanded, target, measured_target)):
        raise ValueError("measured or commanded segment is outside the approved workspace")


def check_sample_timing(sample, previous, limits):
    age = limits.state_age_ns
    if time.monotonic_ns() - sample.host_observed_monotonic_ns > age:
        raise RuntimeError("robot state is stale")
    if sample.robot_time_ms is None:
        raise RuntimeError("robot timestamp is unavailable")
    if previous is not None:
        device_interval_ms = sample.robot_time_ms - previous.robot_time_ms
        host_interval_ns = sample.host_observed_monotonic_ns - previous.host_observed_monotonic_ns
        if device_interval_ms <= 0 or host_interval_ns > age or device_interval_ms > age / 1e6:
            raise RuntimeError("robot samples stopped advancing or arrived too far apart "
                               f"(device={device_interval_ms} ms, host={host_interval_ns / 1e6:.3f} ms, "
                               f"limit={age / 1e6:.3f} ms)")
    speed = sample.estimated_cartesian_velocity_base
    if previous is not None and speed is None:
        raise RuntimeError(f"Cartesian velocity estimate unavailable: {sample.velocity_unavailable_reason}")


def check_robot_interlocks(sample, raw, limits, *, active=False):
    if sample.current_errors != () or sample.robot_mode not in (("Idle", "Move") if active else ("Idle",)):
        raise RuntimeError("robot mode or errors prevent this motion "
                           f"(mode={sample.robot_mode}, errors={sample.current_errors})")
    for field, count in (("joint_contact", 7), ("cartesian_contact", 6),
                         ("joint_collision", 7), ("cartesian_collision", 6)):
        if any(finite_vector(getattr(raw, field, None), count, field)):
            raise RuntimeError(f"robot reported {field}")
    if not limits.contains(sample.ee_position_base_m):
        raise RuntimeError("actual EE is outside the approved workspace")


def check_motion_safety(sample, raw, limits, *, active=False):
    check_robot_interlocks(sample, raw, limits, active=active)
    speed = sample.estimated_cartesian_velocity_base
    if speed is not None:
        linear_speed = math.hypot(*speed.linear_m_s)
        if linear_speed > limits.max_speed:
            raise RuntimeError("estimated linear speed exceeded the approved limit "
                               f"({linear_speed:.6g} > {limits.max_speed:.6g} m/s)")


def stationary_issue(joint_velocities):
    joint = max(range(len(joint_velocities)), key=lambda index: abs(joint_velocities[index]))
    speed = abs(joint_velocities[joint])
    if speed > STATIONARY_JOINT_RAD_S:
        return f"not_stationary (joint {joint + 1}, |dq|={speed:.6g} > {STATIONARY_JOINT_RAD_S:g} rad/s)"
    return None


def check_state(sample, raw, previous, limits, *, active=False):
    """Combined check for the independent, manually supervised motion tools."""
    check_sample_timing(sample, previous, limits)
    check_motion_safety(sample, raw, limits, active=active)
    if not active:
        issue = stationary_issue(sample.joint_velocities_rad_s)
        if issue is not None:
            raise RuntimeError(f"robot is not stationary: {issue}")


def orientation_error(a, b):
    dot = sum(x * y for x, y in zip(a, b))
    return 2 * math.acos(min(1.0, abs(dot)))


def commanded_pose(raw):
    import numpy as np
    from panda_deployment.perception.transforms import rotation_xyzw, validate_transform

    commanded = finite_vector(getattr(raw, "O_T_EE_c", None), 16, "O_T_EE_c")
    pose = validate_transform(np.asarray(commanded).reshape((4, 4), order="F"))
    orientation = tuple(rotation_xyzw(pose[:3, :3]).tolist())
    return tuple(pose[:3, 3].tolist()), orientation


def planner_start(raw, measured, *, require_rest=True):
    position, orientation = commanded_pose(raw)
    if orientation_error(orientation, measured.ee_quaternion_base_xyzw) > ORIENTATION_TOLERANCE_RAD:
        raise RuntimeError("commanded and measured EE orientations disagree")
    if require_rest and not planner_at_rest(raw, measured):
        raise RuntimeError("Franky planner start is not at rest")
    return position, orientation


def planner_at_rest(raw, measured):
    velocity = measured.commanded_cartesian_velocity_base
    acceleration = finite_vector(getattr(raw, "O_ddP_EE_c", None), 6, "O_ddP_EE_c")
    return (velocity is not None and math.hypot(*velocity.linear_m_s) <= 1e-6
            and math.hypot(*velocity.angular_rad_s) <= 1e-6
            and math.hypot(*acceleration[:3]) <= 1e-6 and math.hypot(*acceleration[3:]) <= 1e-6)


def make_motion(sdk, target, orientation, limits, *, hold=False):
    # The SDK's Relative mode uses EE axes. The CLI uses Robot Base axes.
    return sdk.CartesianMotion(
        sdk.Affine(translation=target, quaternion=orientation), sdk.ReferenceType.Absolute,
        relative_dynamics_factor=sdk.RelativeDynamicsFactor(*limits.dynamics_factors),
        return_when_finished=not hold,
    )


def stop_motion(robot, emit, *, sdk, smooth=False, attempts=2):
    """Return whether the control thread exited and any unexpected SDK error."""
    failure = None
    if smooth:
        submitted = False
        try:
            robot.move(sdk.CartesianPoseStopMotion(), asynchronous=True)
            submitted = True
            if robot.join_motion(timeout=STOP_WAIT_S):
                return True, None
        except Exception as exc:
            failure = exc
            emit("controlled_stop_failed", error=repr(exc))
            if submitted:
                return True, failure  # join_motion rethrows only after the control thread has exited.
            try:
                if robot.poll_motion():
                    return True, failure
            except Exception as poll_error:
                emit("controlled_stop_motion_error", error=repr(poll_error))
                return True, poll_error
        else:
            emit("controlled_stop_timeout")
    # libfranka StopMove preempts the control loop and may yield a ControlException.
    for attempt in range(1, attempts + 1):
        stop_error = join_error = None
        joined = False
        try:
            robot.stop()
        except Exception as exc:
            stop_error = exc
        try:
            joined = robot.join_motion(timeout=STOP_WAIT_S)
        except Exception as exc:
            # Franky 0.9.1 joins the thread before rethrowing its stored exception.
            joined, join_error = True, exc
        preempted = (join_error is not None and stop_error is None
                     and isinstance(join_error, getattr(sdk, "ControlException", ()))
                     and str(join_error) == "libfranka: Move command preempted!")
        try:
            emit("stop_attempt", attempt=attempt, stop_error=repr(stop_error) if stop_error else None,
                 joined=joined, join_error=repr(join_error) if join_error else None, preempted=preempted)
        except OSError:
            # Finalization must continue even if the private audit log fails.
            pass
        if joined:
            return True, failure or stop_error or (None if preempted else join_error)
    print("Panda Cartesian motion: stop was not confirmed; use the site stop procedure", file=sys.stderr)
    return False, failure


def open_robot(limits, address):
    # Reuse the read-only version gate before any FCI connection.
    if not check_sdk()["matches_target_python_abi_and_versions"]:
        raise RuntimeError("requires CPython 3.8, franky-panda 0.9.1 and libfranka 0.9.2")
    import franky

    return franky, franky.Robot(
        address,
        default_torque_threshold=limits.torque_threshold,
        default_force_threshold=limits.force_threshold,
        realtime_config=franky.RealtimeConfig.Enforce,
    )


def landing_tolerance_m(distance):
    return max(0.001, 0.05 * distance)
