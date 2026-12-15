"""Deterministic Panda SAC target integration and latest-only offline scheduling."""

from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np

from .control_protocol import PERIOD_NS, PUSH_TASK, Quaternion, RobotMeasurement, XYZ, finite_number, positive_int, unit_quaternion
from .perception.transforms import invert, rotation_matrix_xyzw, transform_point, validate_transform
from .policy import TRAINING_TARGET_MAX_M, TRAINING_TARGET_MIN_M, checked_action, task_control


REACH_TARGET_INFEASIBLE = "reach_target_direction_infeasible"
TARGET_ROUNDOFF_M = 1e-12


def _furthest_within_budget(point_at, center, budget):
    """Find the last feasible point on a curve that starts inside the budget."""
    low, high = 0.0, 1.0
    result = point_at(low)
    for _ in range(40):
        middle = (low + high) / 2
        point = point_at(middle)
        if np.linalg.norm(point - center) <= budget:
            low, result = middle, point
        else:
            high = middle
    return result


def _bounded_reach_target(preferred, previous, lower, upper, budget):
    """Project into the direction box while respecting both target increment caps."""
    if np.any(lower > upper):
        raise ValueError(REACH_TARGET_INFEASIBLE)
    nearest = np.clip(np.zeros(3), lower, upper)
    if budget is not None and np.linalg.norm(nearest) > budget:
        raise ValueError(REACH_TARGET_INFEASIBLE)

    def project(point):
        clipped = np.clip(point, lower, upper)
        if budget is None or np.linalg.norm(clipped) <= budget:
            return clipped
        # With one norm cap, the constrained projection is the clipped
        # projection of a point on the line from measured TCP to the input.
        return _furthest_within_budget(lambda fraction: np.clip(fraction * point, lower, upper), 0, budget)

    target = project(preferred)
    if budget is None or previous is None or np.linalg.norm(target - previous) <= budget:
        return target

    if np.linalg.norm(np.clip(previous, lower, upper) - previous) > budget:
        raise ValueError(REACH_TARGET_INFEASIBLE)
    # The point closest to the previously issued target decides whether its
    # budget intersects the box and measured budget at all.
    closest = project(previous)
    if np.linalg.norm(closest - previous) > budget:
        raise ValueError(REACH_TARGET_INFEASIBLE)
    # Both endpoints satisfy the direction box and measured budget. Moving
    # along this segment preserves them while recovering the preferred target.
    return _furthest_within_budget(lambda fraction: closest + fraction * (target - closest), previous, budget)


def _advance_reach_axes(target, previous, lower, upper, requested, budget):
    """Share progress across requested axes that can still advance."""
    advancing_targets = [target]
    for axis, direction in enumerate(np.sign(requested)):
        if direction == 0:
            continue
        edge = lower if direction > 0 else upper
        if abs(target[axis] - edge[axis]) > TARGET_ROUNDOFF_M:
            continue
        room = upper[axis] - lower[axis]
        shift = min(room, budget) if budget is not None else room
        tighter = edge.copy()
        probe_lower, probe_upper = (tighter, upper) if direction > 0 else (lower, tighter)
        # A temporary bound asks for progress on this axis while retaining
        # every other bound. Back off when that much progress is infeasible.
        while shift > TARGET_ROUNDOFF_M:
            tighter[axis] = edge[axis] + direction * shift
            try:
                advanced = _bounded_reach_target(target, previous, probe_lower, probe_upper, budget)
            except ValueError:
                shift /= 2
            else:
                advancing_targets.append(advanced)
                break
    # All witnesses lie in the same convex feasible set. Their average
    # advances every axis that advanced in any witness, within both caps.
    return target if len(advancing_targets) == 1 else np.mean(advancing_targets, axis=0)


def action_vector(value) -> np.ndarray:
    array = np.asarray(value)
    if array.dtype.kind not in "iuf" or (
        isinstance(value, (tuple, list)) and any(isinstance(item, (bool, np.bool_)) for item in value)
    ):
        raise ValueError("action must contain real numbers")
    return checked_action(array.astype(np.float64))


def robotiq_rpr(gripper_action: float) -> int:
    """Map the SAC absolute gripper target to a candidate Robotiq position byte."""
    action = finite_number(gripper_action, "gripper action")
    return round(255 * (min(1.0, max(-1.0, action)) + 1.0) / 2.0)


@dataclass(frozen=True)
class Candidate:
    raw_action: tuple[float, ...]
    delta_policy_world_m: XYZ
    accumulated_target_world_m: XYZ
    candidate_target_base_m: XYZ  # TCP target, in base coordinates
    candidate_gripper_command: float  # Original continuous SAC driver input
    simulated_gripper_driver: float | None
    candidate_robotiq_rpr: int
    training_target_clipped: bool
    actual_ee_base_m: XYZ | None
    actual_tcp_base_m: XYZ | None
    candidate_ee_target_base_m: XYZ | None
    candidate_ee_quaternion_base_xyzw: Quaternion | None
    execution_disabled: bool = True
    target_rate_limited: bool = False


class ActionAdapter:
    """Track a diagnostic TCP setpoint; previewing a rejected action changes no state."""

    def __init__(self, world_from_base, *, ee_from_tcp=None, policy_task=PUSH_TASK):
        self.policy_task = policy_task
        self.control = task_control(policy_task)
        self.world_from_base = np.array(world_from_base, dtype=np.float64, copy=True)
        self.base_from_world = invert(self.world_from_base)
        self.tcp_offset_in_ee = (
            validate_transform(np.array(ee_from_tcp, dtype=np.float64, copy=True))[:3, 3]
            if ee_from_tcp is not None else None
        )
        self.reset()

    def reset(self):
        self.target_world_m: XYZ | None = None
        self.held_ee_quaternion: Quaternion | None = None

    def tcp_position_base(self, ee_position: XYZ, ee_quaternion: Quaternion) -> XYZ | None:
        if self.tcp_offset_in_ee is None:
            return None
        tcp = np.asarray(ee_position) + rotation_matrix_xyzw(ee_quaternion) @ self.tcp_offset_in_ee
        if not np.isfinite(tcp).all():
            raise ValueError("measured TCP must be finite")
        return tuple(tcp.tolist())

    def _target_poses(self, target_world, orientation):
        target_base = transform_point(self.base_from_world, target_world)
        ee_target = None
        if self.tcp_offset_in_ee is not None and orientation is not None:
            ee_target = tuple((target_base - rotation_matrix_xyzw(orientation) @ self.tcp_offset_in_ee).tolist())
        if not np.isfinite(target_base).all() or (ee_target is not None and not np.isfinite(ee_target).all()):
            raise ValueError("candidate target must be finite")
        return tuple(target_base.tolist()), ee_target

    def guard_reach_target(self, candidate, measured_tcp, commanded_tcp, max_increment_m):
        """Constrain a measured-relative Reach proposal against the live commanded TCP."""
        measured = np.asarray(measured_tcp)
        requested = np.asarray(candidate.delta_policy_world_m)
        commanded_offset = np.asarray(commanded_tcp) - measured
        # Preserve the measured-reference action bounds, including zero axes.
        lower = np.maximum(np.minimum(requested, 0), TRAINING_TARGET_MIN_M - measured)
        upper = np.minimum(np.maximum(requested, 0), TRAINING_TARGET_MAX_M - measured)
        lower = np.where(requested > 0, np.maximum(lower, commanded_offset), lower)
        upper = np.where(requested < 0, np.minimum(upper, commanded_offset), upper)
        previous = None if self.target_world_m is None else np.asarray(self.target_world_m) - measured
        preferred = np.asarray(candidate.accumulated_target_world_m) - measured
        guarded = _bounded_reach_target(preferred, previous, lower, upper, max_increment_m)
        guarded = _advance_reach_axes(guarded, previous, lower, upper, requested, max_increment_m)
        if np.array_equal(guarded, preferred):
            return candidate
        if np.linalg.norm(guarded) <= TARGET_ROUNDOFF_M:
            raise ValueError(REACH_TARGET_INFEASIBLE)
        target_world = measured + guarded
        target_base, ee_target = self._target_poses(target_world, candidate.candidate_ee_quaternion_base_xyzw)
        return replace(candidate, accumulated_target_world_m=tuple(target_world.tolist()),
                       candidate_target_base_m=target_base, candidate_ee_target_base_m=ee_target)

    def preview(self, action, *, seed_tcp_world_m=None, measurement: RobotMeasurement | None = None,
                commanded_orientation=None, require_seed_in_bounds=False, allow_stationary=False,
                max_increment_m=None) -> Candidate:
        raw = action_vector(action)
        actual_ee = actual_tcp = None
        desired_orientation = self.held_ee_quaternion
        if desired_orientation is None and commanded_orientation is not None:
            desired_orientation = unit_quaternion(commanded_orientation, "commanded EE orientation")
        if measurement is not None:
            if not isinstance(measurement, RobotMeasurement) or not measurement.valid:
                raise ValueError("a valid robot measurement is required")
            actual_ee = measurement.ee_position_base_m
            desired_orientation = desired_orientation or measurement.ee_quaternion_base_xyzw
            actual_tcp = self.tcp_position_base(actual_ee, measurement.ee_quaternion_base_xyzw)
        measured_reference = self.control.reference == "measured"
        seed = None if measured_reference else self.target_world_m
        if seed is None:
            if seed_tcp_world_m is None and actual_tcp is not None:
                seed_tcp_world_m = transform_point(self.world_from_base, actual_tcp)
            seed = np.asarray(seed_tcp_world_m, dtype=np.float64)
            if seed.shape != (3,) or not np.isfinite(seed).all():
                raise ValueError("measured TCP reference must be a finite policy-world XYZ")
            if require_seed_in_bounds and (np.any(seed < TRAINING_TARGET_MIN_M) or np.any(seed > TRAINING_TARGET_MAX_M)):
                raise ValueError("measured TCP is outside the training target bounds")
        delta = raw[:3] * self.control.xyz_scale_m
        length = np.linalg.norm(delta)
        rate_limited = max_increment_m is not None and length > max_increment_m
        increment = delta * (max_increment_m / length) if rate_limited else delta
        integrated = seed + increment
        target_world = np.clip(integrated, TRAINING_TARGET_MIN_M, TRAINING_TARGET_MAX_M)
        training_clipped = bool(np.any(integrated != target_world))
        if measured_reference and self.target_world_m is not None and max_increment_m is not None:
            # Measured rebasing must also preserve the cap on changes to the issued target.
            shift = target_world - self.target_world_m
            distance = np.linalg.norm(shift)
            if distance > max_increment_m:
                target_world = self.target_world_m + shift * (max_increment_m / distance)
                rate_limited = True
        if require_seed_in_bounds and not allow_stationary and np.array_equal(target_world, seed):
            raise ValueError("policy XYZ target does not advance inside the training bounds")
        target_base, ee_target = self._target_poses(target_world, desired_orientation)
        gripper = float(raw[3])
        driver = 0.41 * (1 + gripper) if self.policy_task == PUSH_TASK else None
        return Candidate(tuple(raw.tolist()), tuple(delta.tolist()), tuple(target_world.tolist()), target_base,
                         gripper, driver, robotiq_rpr(gripper), training_clipped, actual_ee, actual_tcp, ee_target,
                         desired_orientation, target_rate_limited=bool(rate_limited))

    def accept(self, candidate: Candidate) -> None:
        self.target_world_m = candidate.accumulated_target_world_m
        self.held_ee_quaternion = candidate.candidate_ee_quaternion_base_xyzw


@dataclass(frozen=True)
class TimedAction:
    source: tuple[str, int]
    sequence: int
    timestamp_ns: int
    record: dict

    def __post_init__(self):
        positive_int(self.timestamp_ns, "action timestamp_ns")
        frame_id, epoch = self.source
        if (not isinstance(frame_id, str) or not frame_id or type(epoch) is not int or epoch < 0
                or type(self.sequence) is not int or self.sequence < 0):
            raise ValueError("action requires a camera frame, stream epoch and frame sequence")


@dataclass(frozen=True)
class ControlTick:
    timestamp_ns: int
    missed_cycles: int
    sample: TimedAction | None
    rejection: str | None


class ControlScheduler:
    """A fixed task-rate grid and one pending action, driven by a monotonic clock."""

    def __init__(self, start_ns: int, *, period_ns: int = PERIOD_NS, max_action_age_ns: int | None = None):
        self.next_tick_ns = positive_int(start_ns, "start_ns")
        self.period_ns = positive_int(period_ns, "period_ns")
        self.max_action_age_ns = (self.period_ns if max_action_age_ns is None
                                  else positive_int(max_action_age_ns, "max_action_age_ns"))
        self.pending: TimedAction | None = None
        self._last_source_ns = 0
        self._sequences: dict[tuple[str, int], int] = {}
        self._last_delivered_ns: int | None = None

    def offer(self, sample: TimedAction) -> tuple[TimedAction | None, str | None]:
        if sample.sequence <= self._sequences.get(sample.source, -1):
            return sample, "duplicate_or_out_of_order_action"
        if sample.timestamp_ns < self._last_source_ns:
            return sample, "out_of_order_action_timestamp"
        self._last_source_ns = sample.timestamp_ns
        self._sequences[sample.source] = sample.sequence
        previous, self.pending = self.pending, sample
        return previous, "superseded_action" if previous is not None else None

    def discard_pending(self) -> TimedAction | None:
        sample, self.pending = self.pending, None
        return sample

    def tick(self, now_ns: int) -> ControlTick | None:
        positive_int(now_ns, "tick timestamp_ns")
        if now_ns < self.next_tick_ns:
            return None
        skipped = (now_ns - self.next_tick_ns) // self.period_ns
        self.next_tick_ns += (skipped + 1) * self.period_ns
        sample = self.pending
        if sample is None or sample.timestamp_ns > now_ns:
            return ControlTick(now_ns, skipped + 1, None, "no_new_action")
        self.discard_pending()
        if now_ns - sample.timestamp_ns > self.max_action_age_ns:
            return ControlTick(now_ns, skipped + 1, sample, "expired_action")
        if self._last_delivered_ns is not None and now_ns - self._last_delivered_ns < self.period_ns:
            return ControlTick(now_ns, skipped + 1, sample, "control_tick_too_close")
        self._last_delivered_ns = now_ns
        return ControlTick(now_ns, skipped, sample, None)
