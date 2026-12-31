"""Frozen position supervision rules for historical studies only."""

import math
from pathlib import Path

from panda_deployment.franky_motion import (
    Limits, ORIENTATION_TOLERANCE_RAD, SIMULATION_DEFAULT, orientation_error, read_limits,
)


def load_offline(path=None):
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
    return Limits._parse(config, path, source)


def task_target_speed_m_s(limits):
    return limits.dynamics.velocity_m_s / math.sqrt(3)


def push_increment_m(limits, period_ns):
    return task_target_speed_m_s(limits) * period_ns / 1e9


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
