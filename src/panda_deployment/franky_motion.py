"""Shared Franky configuration and guarded Cartesian motion primitives."""

from __future__ import annotations

import json
import math
import sys
import time
from dataclasses import dataclass, replace
from functools import cached_property
from operator import attrgetter
from pathlib import Path
from typing import Literal, Optional

from .control_protocol import finite_number, finite_vector, positive_int
from .franky_sdk import check_sdk

SIMULATION_DEFAULT = Path(__file__).resolve().parents[2] / "configs/defaults/simulation.json"
FIRST_MOVE_POSITION_CAP_M = 0.002
POSITION_FIELDS = (
    "initial_displacement_limit_m", "motion_displacement_limit_m", "translation_budget_m",
    "tracking_error_limit_m", "target_error_limit_m", "reset_entry_limit_m",
)
DEFAULT_SPEED_M_S = 0.005
DEFAULT_ACCEL_M_S2 = 0.025
DEFAULT_JERK_M_S3 = 0.25
# Translation (m/s, m/s², m/s³). Legacy and first move retain robot.hpp denominators.
LEGACY_REFERENCE_LIMITS = (1.7, 13.0, 6500.0)
# Franky 0.9.1 CartesianWaypointMotion::getAbsoluteInputLimits(), per translation axis.
# https://github.com/TimSchneider42/franky/blob/v0.9.1/src/motion/cartesian_waypoint_motion.cpp#L116-L134
FRANKY_CARTESIAN_AXIS_LIMITS = (0.68, 1.6, 416.0)
FACTOR_KEY = "relative_dynamics_factor"
LAB_REACH_FACTOR = 0.05
LAB_HOME_EE = (.435, -.038, .149)  # Robot Base, identity EE rotation
LAB_MIN_DELTA = (-.200, -.200, -.060)
LAB_MAX_DELTA = (.300, .200, .300)
PLANNER_FIELDS = ("max_speed_m_s", "max_acceleration_m_s2", "max_jerk_m_s3")
FIRST_MOVE_TIMEOUT_S = 5.0
MANUAL_TIMEOUT_S = 60.0
PREVIEW_TOLERANCE_M = 0.00025
MIN_OBSERVED_M = 0.0001
POLL_S = 0.020
MAX_SAMPLE_AGE_NS = 100_000_000
STOP_WAIT_S = 2.0
STATIONARY_JOINT_RAD_S = 0.005
# Offline wrist settlement criteria, independent of in-motion speed limits.
WRIST_REST_LINEAR_M_S = 0.001
WRIST_REST_ANGULAR_RAD_S = 0.005
ORIENTATION_TOLERANCE_RAD = math.radians(1)


def capped(value, upper, name):
    value = finite_number(value, name)
    if value <= 0:
        raise ValueError(f"{name} must be positive")
    return min(value, upper)


@dataclass(frozen=True)
class ResolvedDynamics:
    """Franky motion factors and the corresponding translation norms for diagnostics."""
    source: Literal["legacy", "approved_dynamics", "first_move", "relative_dynamics_factor"]
    velocity_m_s: float
    acceleration_m_s2: float
    jerk_m_s3: float
    input_factors: Optional[tuple] = None

    @classmethod
    def from_factors(cls, value):
        """Keep SDK inputs exact. Derive SI norms for reporting and existing consumers."""
        if not isinstance(value, (list, tuple)):
            value = [value] * 3
        factors = finite_vector(value, 3, FACTOR_KEY)
        if any(not 0 < f <= 1 for f in factors):
            raise ValueError(f"{FACTOR_KEY} components must be in (0, 1]")
        norms = tuple(f * (axis * math.sqrt(3)) for f, axis in zip(factors, FRANKY_CARTESIAN_AXIS_LIMITS))
        return cls(FACTOR_KEY, *norms, input_factors=factors)

    @classmethod
    def parse(cls, config, safety, first_move, require_approved):
        for section in (config, safety):
            approved = section.get("approved_dynamics")
            if isinstance(approved, dict) and FACTOR_KEY in approved:
                raise ValueError(f"{FACTOR_KEY} must replace approved_dynamics")
        if safety is not config and FACTOR_KEY in config:
            raise ValueError(f"{FACTOR_KEY} must be inside safety")
        if FACTOR_KEY in safety:
            if first_move:
                raise ValueError(f"{FACTOR_KEY} is not supported for first_move")
            if any(k in section for section in (config, safety)
                   for k in ("approved_dynamics", *PLANNER_FIELDS)):
                raise ValueError(f"{FACTOR_KEY} conflicts with SI planning limits")
            return cls.from_factors(safety[FACTOR_KEY])
        if not first_move and "approved_dynamics" in safety:
            approved = safety["approved_dynamics"]
            if not isinstance(approved, dict):
                raise ValueError("approved_dynamics must be an object")
            return cls("approved_dynamics", *(capped(approved.get(k), math.inf, f"approved_dynamics.{k}")
                                              for k in PLANNER_FIELDS))
        if require_approved:
            raise ValueError("Reach execution requires explicit approved_dynamics in the hardware limits")
        return cls("first_move" if first_move else "legacy",
                   capped(safety.get("max_speed_m_s", DEFAULT_SPEED_M_S), DEFAULT_SPEED_M_S, "max_speed_m_s"),
                   capped(config.get("max_acceleration_m_s2", DEFAULT_ACCEL_M_S2), DEFAULT_ACCEL_M_S2, "acceleration"),
                   capped(config.get("max_jerk_m_s3", DEFAULT_JERK_M_S3), DEFAULT_JERK_M_S3, "jerk"))

    @property
    def approved(self):
        return self.source in ("approved_dynamics", FACTOR_KEY)

    @property
    def reference(self):
        return FRANKY_CARTESIAN_AXIS_LIMITS if self.approved else LEGACY_REFERENCE_LIMITS

    @cached_property
    def factors(self):
        if self.input_factors is not None:
            return self.input_factors
        norms = (self.velocity_m_s, self.acceleration_m_s2, self.jerk_m_s3)
        return tuple(value / (bound * math.sqrt(3)) for value, bound in zip(norms, self.reference))

    def franky_factor(self, sdk):
        return sdk.RelativeDynamicsFactor(*self.factors)

    @property
    def planner_axis_limits(self):
        """Theoretical v/a/j with unit global factor, including on the legacy path."""
        return tuple(f * bound for f, bound in zip(self.factors, FRANKY_CARTESIAN_AXIS_LIMITS))


def position_limits(config, safety, first_move, reach_only):
    # Reject old files even on the first-move path. Ignoring a stricter value would be unsafe.
    if "max_step_m" in config or "max_step_m" in safety:
        raise ValueError("max_step_m was removed; migrate approved values to position_limits")
    cap = FIRST_MOVE_POSITION_CAP_M if first_move else math.inf
    if first_move and "position_limits" not in safety:
        return dict.fromkeys(POSITION_FIELDS, cap)
    values = safety.get("position_limits")
    required = set(POSITION_FIELDS)
    if reach_only and not first_move:
        required.remove("translation_budget_m")
    if not isinstance(values, dict) or not required <= values.keys() <= set(POSITION_FIELDS):
        raise ValueError("invalid position_limits, required: " + ", ".join(sorted(required)))
    return {name: capped(values[name], cap, "position_limits." + name) if name in values else None
            for name in POSITION_FIELDS}


def read_limits(path):
    with path.open(encoding="utf-8") as file:
        config = json.load(file)
    if not isinstance(config, dict) or not isinstance(config.get("safety", config), dict):
        raise ValueError("expected a limits object")
    if "offline_only" in config and config["offline_only"] is not True:
        raise ValueError("offline_only must be true when present")
    return config


@dataclass(frozen=True)
class Limits:
    workspace_min: tuple
    workspace_max: tuple
    torque_threshold: float
    force_threshold: float
    initial_displacement_limit_m: float
    motion_displacement_limit_m: float
    translation_budget_m: Optional[float]
    tracking_error_limit_m: float
    target_error_limit_m: float
    reset_entry_limit_m: float
    dynamics: ResolvedDynamics
    timeout: float
    state_age_ns: int
    preview_tolerance: float
    single_axis: bool
    configuration_source: str
    configuration_path: str
    measured_ee_speed_limit_m_s: Optional[float] = None
    measured_ee_speed_warning_m_s: Optional[float] = None
    tcp_offset_ee_m: Optional[tuple] = None
    pad_offsets_by_width_m: Optional[tuple] = None
    dynamic_tcp_workspace: Optional[tuple] = None
    robotiq_caps: Optional[tuple] = None
    stream_orientation_limit_rad: float = ORIENTATION_TOLERANCE_RAD

    @cached_property
    def tcp_workspace(self):
        if self.dynamic_tcp_workspace is not None:
            return self.dynamic_tcp_workspace
        if self.tcp_offset_ee_m is None:
            return None
        # The fixed Base box is translated once at the nominal Home orientation.
        return tuple(tuple(x + d for x, d in zip(bound, self.tcp_offset_ee_m))
                     for bound in (self.workspace_min, self.workspace_max))

    def check_tcp(self, position, quaternion, label):
        if self.tcp_workspace is None:
            return
        from .perception.transforms import rotation_matrix_xyzw
        rotation = rotation_matrix_xyzw(quaternion)
        low, high = self.tcp_workspace
        # The box is convex. Checking every knot covers all interpolated openings
        # even while the fingers move between two controller samples.
        offsets = (row[1:] for row in self.pad_offsets_by_width_m) if self.pad_offsets_by_width_m else (self.tcp_offset_ee_m,)
        for offset in offsets:
            rotated = rotation @ offset
            if not all(a <= p + d <= b for a, p, d, b in zip(low, position, rotated, high)):
                raise RuntimeError(f"{label} TCP is outside the approved workspace")

    @property
    def reset_segment_limit_m(self):
        return translation_budget_m(self) / 2

    # Read-only access for existing callers and the original reset protocol.
    @property
    def max_speed(self):
        if self.measured_ee_speed_limit_m_s is not None:
            return self.measured_ee_speed_limit_m_s
        if self.dynamics.source == FACTOR_KEY:
            raise ValueError(f"{FACTOR_KEY} requires explicit measured_ee_speed_limit_m_s")
        return self.dynamics.velocity_m_s

    @property
    def planning_speed_warning(self):
        """Compare theoretical planning bounds with the independent measured norm limit."""
        if self.measured_ee_speed_limit_m_s is None:
            return None
        if self.dynamics.planner_axis_limits[0] > self.max_speed:
            return "single_axis_planning_speed_exceeds_measured_limit"
        if self.dynamics.velocity_m_s > self.max_speed:
            return "planning_speed_norm_exceeds_measured_limit"
        return None

    dynamics_factors = property(attrgetter("dynamics.factors"))

    @property
    def dynamics_profile(self):
        d = self.dynamics
        return d.source, d.acceleration_m_s2, d.jerk_m_s3

    @classmethod
    def load(cls, path, *, first_move=False, require_approved_dynamics=False, reach_only=False, object_task=None):
        """Hardware only. Never read or merge simulation defaults here."""
        path = Path(path).resolve()
        config = read_limits(path)
        safety = config.get("safety", config)
        if path == SIMULATION_DEFAULT or any(
                key in section for section in (config, safety)
                for key in ("offline_only", "configuration_source", "execution_mode")):
            raise ValueError("hardware limits require a site file without offline or mode declarations")
        if object_task is not None:
            from .lab_tasks import DYNAMIC_TASKS, SITE_LIMIT_TASKS
            if object_task not in SITE_LIMIT_TASKS or config.get("lab_task") != object_task:
                raise ValueError("Controller task does not match the site limits")
            limits = cls._parse(config, path, "hardware_explicit", require_approved_dynamics=True, reach_only=True)
            if object_task in DYNAMIC_TASKS:
                return limits.with_dynamic_tool(config)
            offset = finite_vector(config.get("tcp_offset_ee_m"), 3, "tcp_offset_ee_m")
            return replace(limits, tcp_offset_ee_m=offset)
        return cls._parse(config, path, "hardware_explicit", first_move, require_approved_dynamics, reach_only)

    def with_dynamic_tool(self, config):
        from .action_adapter import PadCalibration
        if config.get("tcp_offset_ee_m") is not None:
            raise ValueError("Dynamic gripper cannot use a fixed TCP offset")
        pads = PadCalibration(config.get("pad_offsets_by_width_m"))
        bounds = tuple(finite_vector(config.get(k), 3, k) for k in
                       ("tcp_workspace_min_base_m", "tcp_workspace_max_base_m"))
        if any(a >= b for a,b in zip(*bounds)):
            raise ValueError("Invalid dynamic TCP workspace")
        caps = tuple(config.get(k) for k in ("robotiq_max_speed", "robotiq_max_force"))
        if any(type(x) is not int or not 0 <= x <= 255 for x in caps):
            raise ValueError("Dynamic gripper requires approved Robotiq speed and force byte limits")
        return replace(self, pad_offsets_by_width_m=tuple(map(tuple, pads.table.tolist())),
                       dynamic_tcp_workspace=bounds, robotiq_caps=caps)

    @classmethod
    def lab_reach(cls):
        return cls.lab_task("reach")

    @classmethod
    def lab_task(cls, task):
        """Shared Lab motion envelope. Bind physical tool data before use."""
        from .lab_tasks import (
            CLOSED_OFFSET, DYNAMIC_TASKS, DYNAMIC_TOOL, LAB_EE_SPEED_LIMIT_M_S,
            LAB_EE_SPEED_WARNING_M_S, TASKS,
        )
        if task not in TASKS:
            raise ValueError("Unknown Lab task")

        def bound(delta):
            return tuple(round(x + d, 9) for x, d in zip(LAB_HOME_EE, delta))

        config = dict(workspace_min_base_m=bound(LAB_MIN_DELTA),
                      workspace_max_base_m=bound(LAB_MAX_DELTA),
                      existing_uniform_torque_threshold_nm=20.,
                      existing_uniform_force_threshold_n=30.,
                      position_limits=dict.fromkeys(POSITION_FIELDS, .045),
                      measured_ee_speed_limit_m_s=LAB_EE_SPEED_LIMIT_M_S,
                      relative_dynamics_factor=LAB_REACH_FACTOR)
        limits = cls._parse(config, f"builtin://lab/{task}", "hardware_explicit",
                            require_approved_dynamics=True, reach_only=True)
        limits = replace(limits, measured_ee_speed_warning_m_s=LAB_EE_SPEED_WARNING_M_S,
                         stream_orientation_limit_rad=math.radians(3))
        if task in DYNAMIC_TASKS:
            if not DYNAMIC_TOOL:
                raise ValueError("Missing built-in Robotiq pad calibration, TCP workspace and speed/force caps")
            return limits.with_dynamic_tool(DYNAMIC_TOOL)
        return replace(limits, tcp_offset_ee_m=CLOSED_OFFSET)

    @classmethod
    def load_offline(cls, path=None):
        """A complete study file replaces the default. Position-only overrides inherit other fields."""
        source = "simulation_default" if path is None else "offline_explicit"
        path = SIMULATION_DEFAULT if path is None else Path(path).resolve()
        config = read_limits(path)
        if source == "offline_explicit" and set(config) <= {"offline_only", "position_limits"}:
            overrides = config.get("position_limits")
            if not isinstance(overrides, dict) or not overrides:
                raise ValueError("offline overrides require a nonempty position_limits object")
            config = read_limits(SIMULATION_DEFAULT)
            config["position_limits"].update(overrides)
        return cls._parse(config, path, source)

    @classmethod
    def _parse(cls, config, path, source, first_move=False, require_approved_dynamics=False, reach_only=False):
        safety = config.get("safety", config)
        low = finite_vector(safety.get("workspace_min_base_m"), 3, "workspace_min_base_m")
        high = finite_vector(safety.get("workspace_max_base_m"), 3, "workspace_max_base_m")
        if any(a >= b for a, b in zip(low, high)):
            raise ValueError("workspace minimum must be below maximum on every axis")
        torque = capped(config.get("existing_uniform_torque_threshold_nm"), math.inf, "torque threshold")
        force = capped(config.get("existing_uniform_force_threshold_n"), math.inf, "force threshold")
        positions = position_limits(config, safety, first_move, reach_only)
        if first_move:
            timeout = capped(config.get("motion_timeout_s", FIRST_MOVE_TIMEOUT_S), FIRST_MOVE_TIMEOUT_S, "motion timeout")
        else:
            timeout = capped(config.get("motion_timeout_s", MANUAL_TIMEOUT_S), math.inf, "motion timeout")
        dynamics = ResolvedDynamics.parse(config, safety, first_move, require_approved_dynamics)
        preview = capped(config.get("position_tolerance_m", PREVIEW_TOLERANCE_M),
                         PREVIEW_TOLERANCE_M, "preview tolerance")
        state_age = min(MAX_SAMPLE_AGE_NS, *(
            positive_int(safety.get(field, MAX_SAMPLE_AGE_NS), field)
            for field in ("max_state_age_ns", "watchdog_timeout_ns")
        ))
        # Preserve error precedence: preview and watchdog validation precede the factor check.
        if any(not 0 < factor <= 1 for factor in dynamics.factors):
            raise ValueError("Cartesian dynamics are outside Franky 0.9.1's relative factor range (0, 1]")
        key = "measured_ee_speed_limit_m_s"
        approved = safety.get("approved_dynamics")
        if (safety is not config and key in config) or (isinstance(approved, dict) and key in approved):
            raise ValueError(f"{key} must be a sibling of approved_dynamics")
        speed = None
        if dynamics.source == FACTOR_KEY and key not in safety:
            raise ValueError(f"{FACTOR_KEY} requires explicit {key}")
        if key in safety:
            speed = capped(safety[key], math.inf, key)
            if first_move:
                speed = min(speed, dynamics.velocity_m_s)
            elif not dynamics.approved:
                raise ValueError(f"{key} requires approved_dynamics")
        return cls(low, high, torque, force, **positions, dynamics=dynamics, timeout=timeout,
                   measured_ee_speed_limit_m_s=speed,
                   state_age_ns=state_age, preview_tolerance=preview, single_axis=first_move,
                   configuration_source=source, configuration_path=str(path))

    def contains(self, point):
        return all(a <= value <= b for value, a, b in zip(point, self.workspace_min, self.workspace_max))

    @property
    def task_target_speed_m_s(self):
        return self.dynamics.velocity_m_s / math.sqrt(3)

    def push_increment_m(self, period_ns):
        return self.task_target_speed_m_s * period_ns / 1e9

    def validator_limits(self):
        """Fixed version-1 Reset wire fields, independent of internal configuration layout."""
        return dict(workspace_min=self.workspace_min, workspace_max=self.workspace_max,
                    torque_threshold=self.torque_threshold, force_threshold=self.force_threshold,
                    max_step=translation_budget_m(self), max_speed=self.max_speed, dynamics_factors=self.dynamics_factors,
                    timeout=self.timeout, state_age_ns=self.state_age_ns,
                    preview_tolerance=self.preview_tolerance, single_axis=self.single_axis)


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


def ee_distances(measured, commanded, target):
    """Three distinct EE distances on one base-frame snapshot, in receipt order."""
    return dict(commanded_to_target_ee_m=math.dist(commanded, target),
                measured_to_commanded_ee_m=math.dist(measured, commanded),
                measured_to_target_ee_m=math.dist(measured, target))


def translation_delta(target, commanded):
    return tuple(goal - start for goal, start in zip(target, commanded))


def translation_budget_m(limits):
    """Shared by submission and Reset, including callers with only a step and workspace."""
    if limits.translation_budget_m is None:
        raise ValueError("translation_budget_m required for bounded motion")
    return limits.translation_budget_m


def measured_velocity_limit_m_s(limits):
    """Norm of the observed linear velocity, without planner or Push scaling."""
    return limits.max_speed


def check_translation(actual, commanded, target, limits, *, delta=None, allow_zero=False, authorized_start=None):
    # Equal origins can share the segment check only if its budget is at least as strict.
    if authorized_start is not None and (
            delta is not None or authorized_start != actual or authorized_start != commanded
            or limits.initial_displacement_limit_m < translation_budget_m(limits)):
        if math.dist(authorized_start, target) > limits.initial_displacement_limit_m:
            raise ValueError("target_step_limit")
    if delta is None:
        delta = translation_delta(target, commanded)
    # Keep both the initial gap and the requested movement within one budget.
    step = math.hypot(*delta)
    if step == 0 and not allow_zero:
        raise ValueError("specify a nonzero Robot Base translation")
    if step + math.dist(actual, commanded) > translation_budget_m(limits):
        raise ValueError("initial EE gap plus requested translation exceeds the step limit")
    check_segment_workspace(actual, commanded, target, limits, delta)


def check_segment_workspace(actual, commanded, target, limits, delta):
    measured_target = tuple(start + change for start, change in zip(actual, delta))
    if not all(limits.contains(p) for p in (actual, commanded, target, measured_target)):
        raise ValueError("measured or commanded segment is outside the approved workspace")


def check_reach_target(actual, commanded, target, limits):
    """Streaming Reach requests are absolute waypoints, not bounded single moves."""
    check_segment_workspace(actual, commanded, target, limits, translation_delta(target, commanded))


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


def check_robot_interlocks(sample, raw, limits, *, active=False, joint=False, lab_stream=False):
    if sample.current_errors != () or sample.robot_mode not in (("Idle", "Move") if active else ("Idle",)):
        raise RuntimeError("robot mode or errors prevent this motion "
                           f"(mode={sample.robot_mode}, errors={sample.current_errors})")
    contacts = {}
    for field, count in (("joint_collision", 7), ("cartesian_collision", 6),
                         ("joint_contact", 7), ("cartesian_contact", 6)):
        flags = finite_vector(getattr(raw, field, None), count, field)
        if any(flags):
            if not lab_stream or not field.endswith("_contact"):
                raise RuntimeError(f"robot reported {field}")
            contacts[field] = [i for i, flag in enumerate(flags, 1) if flag]
    if not limits.contains(sample.ee_position_base_m):
        raise RuntimeError("actual EE is outside the approved workspace")
    if limits.tcp_workspace is not None:
        limits.check_tcp(sample.ee_position_base_m, sample.ee_quaternion_base_xyzw, "actual")
        command, orientation = reference_pose(raw, joint=joint)
        if not limits.contains(command):
            raise RuntimeError("commanded EE is outside the approved workspace")
        limits.check_tcp(command, orientation, "commanded")
    return contacts


def check_motion_safety(sample, raw, limits, *, active=False, joint=False):
    check_robot_interlocks(sample, raw, limits, active=active, joint=joint)
    speed = sample.estimated_cartesian_velocity_base
    if speed is not None:
        linear_speed = math.hypot(*speed.linear_m_s)
        speed_limit = measured_velocity_limit_m_s(limits)
        if linear_speed > speed_limit:
            raise RuntimeError("estimated linear speed exceeded the approved limit "
                               f"({linear_speed:.6g} > {speed_limit:.6g} m/s)")


def stationary_issue(joint_velocities, *, limit=STATIONARY_JOINT_RAD_S):
    joint = max(range(len(joint_velocities)), key=lambda index: abs(joint_velocities[index]))
    speed = abs(joint_velocities[joint])
    if speed > limit:
        return f"not_stationary (joint {joint + 1}, |dq|={speed:.6g} > {limit:g} rad/s)"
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


class ActiveTargetError(ValueError):
    """The measured EE is too far from the already active target."""


def check_motion_envelope(sample, start, target, limits, *, stream):
    """Check the active target on the current sample, independently of admission."""
    actual = sample.ee_position_base_m
    error = math.dist(actual, target)
    if error > limits.target_error_limit_m:
        raise ActiveTargetError("measured EE exceeded the motion bounds")
    if not stream and math.dist(actual, start.ee_position_base_m) > limits.motion_displacement_limit_m:
        raise ValueError("measured EE exceeded the motion bounds")
    limit = limits.stream_orientation_limit_rad if stream else ORIENTATION_TOLERANCE_RAD
    angle = orientation_error(sample.ee_quaternion_base_xyzw, start.ee_quaternion_base_xyzw)
    # acos can round the exact boundary a few ulps above the threshold.
    if angle > limit + 1e-12:
        raise ValueError(f"EE orientation deviation from start {math.degrees(angle):.6f} deg "
                         f"exceeds {math.degrees(limit):g} deg")
    return error


def commanded_pose(raw):
    return reference_pose(raw, joint=False)


def reference_pose(raw, *, joint):
    """Select by control mode, never by trying alternatives after invalid data."""
    field = "O_T_EE_d" if joint else "O_T_EE_c"
    import numpy as np
    from panda_deployment.perception.transforms import rotation_xyzw, validate_transform

    commanded = finite_vector(getattr(raw, field, None), 16, field)
    try:
        pose = validate_transform(np.asarray(commanded).reshape((4, 4), order="F"))
    except ValueError as exc:
        raise ValueError(f"{field} bottom row={commanded[3::4]}: {exc}") from exc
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


def validate_cartesian_target(raw, sample, command, limits, *, origin, updating, stream, reach_stream,
                              requested_distance):
    """Admission only. Check the original authorization before the commanded segment."""
    target = command.target_ee_position_base_m
    if not updating and not reach_stream and math.dist(origin, target) > limits.initial_displacement_limit_m:
        raise ValueError("target_step_limit")
    commanded, orientation = (commanded_pose(raw) if updating
                              else planner_start(raw, sample, require_rest=not stream))
    if orientation_error(command.target_ee_quaternion_base_xyzw, orientation) > 1e-4:
        raise ValueError("target must hold the current commanded EE orientation")
    limits.check_tcp(target, command.target_ee_quaternion_base_xyzw, "target")
    if reach_stream:
        check_reach_target(sample.ee_position_base_m, commanded, target, limits)
    else:
        check_translation(sample.ee_position_base_m, commanded, target, limits, allow_zero=stream)
    if requested_distance < MIN_OBSERVED_M and not stream:
        raise ValueError("target is too close to the measured EE for a one-shot motion")


def make_motion(sdk, target, orientation, limits, *, hold=False):
    return cartesian_motion(sdk, target, orientation, limits.dynamics, hold=hold)


def cartesian_motion(sdk, target, orientation, dynamics: ResolvedDynamics, *, hold):
    # The SDK's Relative mode uses EE axes. The CLI uses Robot Base axes.
    return sdk.CartesianMotion(
        sdk.Affine(translation=target, quaternion=orientation), sdk.ReferenceType.Absolute,
        relative_dynamics_factor=dynamics.franky_factor(sdk),
        return_when_finished=not hold,
    )


def stop_motion(robot, emit, *, sdk, smooth=False, attempts=2, joint=False,
                fail_on_smooth_timeout=False, smooth_pending=False, final_brake=None, supervise=None):
    """Return whether the control thread exited and any unexpected SDK error."""
    failure = None
    # Never submit a replacement joint trajectory for a stop (Franky v0.9.1).
    if smooth and not joint:
        submitted = smooth_pending
        try:
            # A manual cancellation during registration joins the existing
            # brake. Faults still take the immediate StopMove path below.
            if not submitted:
                stop = final_brake() if final_brake else sdk.CartesianPoseStopMotion()
                robot.move(stop, asynchronous=True)
                submitted = True
            if supervise is None:
                if robot.join_motion(timeout=STOP_WAIT_S):
                    return True, None
            else:
                deadline = time.monotonic() + STOP_WAIT_S
                while time.monotonic() < deadline:
                    if robot.join_motion(timeout=POLL_S):
                        return True, None
                    try:
                        supervise()
                    except Exception as exc:
                        # The motion is still live. Force the existing StopMove fallback.
                        failure = exc
                        break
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
            if failure is not None:
                emit("final_brake_interrupted", error=repr(failure))
            else:
                if fail_on_smooth_timeout:
                    failure = TimeoutError("controlled_stop_timeout")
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
    print("Panda motion: stop was not confirmed; use the site stop procedure", file=sys.stderr)
    return False, failure


def open_robot(limits, address, *, reviewed_task=None, home_only=False, before_connect=None):
    if limits.configuration_source != "hardware_explicit":
        raise ValueError("offline limits cannot open a hardware connection")
    from .lab_tasks import HOME_TASKS
    if reviewed_task not in HOME_TASKS or limits != Limits.lab_task(reviewed_task):
        raise RuntimeError("FCI connection quarantined outside reviewed Lab task startup")
    if not check_sdk()["matches_target_python_abi_and_versions"]:
        raise RuntimeError("Reviewed project SDK mismatch")
    import franky
    if not home_only:
        from .franky_sdk import install_brake
        install_brake(franky, limits)
    if before_connect is not None:
        before_connect(franky)
    return franky, franky.Robot(
        address, default_torque_threshold=limits.torque_threshold,
        default_force_threshold=limits.force_threshold,
        realtime_config=franky.RealtimeConfig.Enforce,
    )


def landing_tolerance_m(distance):
    return max(0.001, 0.05 * distance)


def wrist_twist_quiet(sample):
    """Only count measured pose differences over a fresh, advancing interval."""
    twist = sample.estimated_cartesian_velocity_base
    return (twist is not None and sample.velocity_dt_ms is not None
            and 0 < sample.velocity_dt_ms <= MAX_SAMPLE_AGE_NS / 1e6
            and math.hypot(*twist.linear_m_s) <= WRIST_REST_LINEAR_M_S
            and math.hypot(*twist.angular_rad_s) <= WRIST_REST_ANGULAR_RAD_S)


def confirm_home_stop(sdk, robot, reader, limits, joined, emit, *, joint, verify_joint=None):
    # A rejected submission or a failed poll may already have joined the worker.
    # Do not start a fresh stop trajectory on an idle robot.
    if not joined:
        try:
            joined = robot.poll_motion()
        except Exception:
            # Unknown worker state: use StopMove rather than another trajectory.
            smooth = False
        else:
            smooth = not joined
        if not joined:
            events = []
            stopped, error = stop_motion(robot, lambda *a, **k: events.append((a, k)),
                                         sdk=sdk, smooth=smooth, joint=joint)
            for args, fields in events:
                emit(*args, **fields)
            if not stopped:
                raise RuntimeError("SDK thread did not exit")
            if error:
                emit("stop_sdk_error", error=str(error))
                if joint:
                    raise RuntimeError("joint stop SDK error") from error
    deadline = time.monotonic() + STOP_WAIT_S
    last = None
    count = 0
    while time.monotonic() < deadline:
        time.sleep(POLL_S)
        sample = reader.read_state()
        check_sample_timing(sample, last, limits)
        if joint and last is None:
            # The first interval straddles braking. Check the baseline pose, joints
            # and interlocks, then require two quiet intervals entirely after join.
            if sample.velocity_unavailable_reason in ("robot_time_repeated", "robot_time_regressed"):
                raise RuntimeError("robot time did not advance after wrist stop")
            sample = replace(sample, estimated_cartesian_velocity_base=None, velocity_dt_ms=None,
                             velocity_unavailable_reason="wrist_stop_baseline")
        last = sample
        if joint:
            if verify_joint is None:
                raise RuntimeError("joint stop verifier missing")
            verify_joint(sample)
        if (sample.robot_mode == "Idle" and not stationary_issue(sample.joint_velocities_rad_s)
                and (not joint or wrist_twist_quiet(sample))):
            count += 1
            if count == 2 and time.monotonic() < deadline:
                emit("stop_confirmed")
                return
        else:
            count = 0
    raise RuntimeError("stationary Idle feedback missing")
