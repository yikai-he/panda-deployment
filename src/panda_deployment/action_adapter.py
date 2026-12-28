"""Deterministic Panda target integration and latest-only offline scheduling."""

from __future__ import annotations

from dataclasses import asdict, dataclass

import numpy as np

from .control_protocol import PERIOD_NS, PUSH_TASK, Quaternion, RobotMeasurement, XYZ, finite_number, finite_vector, positive_int, unit_quaternion
from .perception.transforms import invert, rotation_matrix_xyzw, transform_point, validate_transform
from .lab_tasks import DYNAMIC_TCP_TARGET_MARGIN_M, CONTROL, DYNAMIC_POLICIES, DYNAMIC_TASKS, DYNAMIC_TCP_BOUNDS, LAB_POLICY_IDS, mode
from .policy import LAB_WORLD_FROM_BASE, LAB_GRIPPER_ACTION, TRAINING_TARGET_MAX_M, TRAINING_TARGET_MIN_M, checked_action, task_control


def action_vector(value) -> np.ndarray:
    array = np.asarray(value)
    if array.dtype.kind not in "iuf" or (
        isinstance(value, (tuple, list)) and any(isinstance(item, (bool, np.bool_)) for item in value)
    ):
        raise ValueError("action must contain real numbers")
    return checked_action(array.astype(np.float64))


_LAB_BASE_FROM_WORLD = invert(np.asarray(LAB_WORLD_FROM_BASE, float))


# Base -> World is a signed axis permutation plus translation, so the two
# opposite corners suffice. Keep non-dynamic policy contracts unchanged.
_DEFAULT_BOUNDS = (TRAINING_TARGET_MIN_M, TRAINING_TARGET_MAX_M)
_DYNAMIC_BOUNDS = np.sort([
    transform_point(np.asarray(LAB_WORLD_FROM_BASE, float), corner)
    for corner in DYNAMIC_TCP_BOUNDS
], axis=0)


def _integrate_target(seed, delta, bounds):
    integrated = seed + delta
    target = np.clip(integrated, *bounds)
    return target, bool(np.any(integrated != target))


def lab_masked_action(task, action):
    raw = action_vector(action)
    if mode(task) == "fixed_closed":
        raw[3] = LAB_GRIPPER_ACTION
    return raw


def lab_action_preview(task, action, tcp_world_m=None):
    """Apply the training mask and project a Lab-v3 action without hardware access."""
    raw = lab_masked_action(task, action)
    delta = raw[:3] * CONTROL["scale"]
    result = dict(masked_action=raw.tolist(),
                  requested_delta_base_m=(_LAB_BASE_FROM_WORLD[:3, :3] @ delta).tolist())
    if tcp_world_m is not None:
        seed = np.asarray(tcp_world_m, dtype=float)
        if seed.shape != (3,) or not np.isfinite(seed).all():
            raise ValueError("Expected finite measured TCP XYZ")
        bounds = _DYNAMIC_BOUNDS if task in DYNAMIC_TASKS or task == "button" else _DEFAULT_BOUNDS
        target, clipped = _integrate_target(seed, delta, bounds)
        result.update(target_tcp_base_m=transform_point(_LAB_BASE_FROM_WORLD, target).tolist(), clipped=clipped)
    return result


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
    target_limit_reasons: tuple[str, ...] = ()

    def preview_fields(self):
        return asdict(self)


class PadCalibration:
    """Tabulated [opening, dx, dy, dz] rows, all metres in the controller EE frame."""

    def __init__(self, rows):
        a = np.asarray(rows, dtype=float)
        if (a.ndim != 2 or a.shape[1] != 4 or len(a) < 2 or not np.isfinite(a).all()
                or not 0 <= a[0, 0] < a[-1, 0] <= .085 or np.any(np.diff(a[:, 0]) <= 0)):
            raise ValueError("Dynamic gripper needs a dynamic TCP table sorted by opening")
        self.table = a

    @property
    def calibration_id(self):
        import hashlib
        return hashlib.sha256(self.table.astype("<f8").tobytes()).hexdigest()

    def offset(self, width):
        a = self.table
        if width is None or not a[0, 0] <= width <= a[-1, 0]:
            raise ValueError("Opening outside measured TCP range")
        return np.array([np.interp(width, a[:, 0], column) for column in a[:, 1:].T])

    def tcp(self, row):
        offset = self.offset(row["gripper_width_m"])
        R = rotation_matrix_xyzw(row["ee_quaternion_base_xyzw"])
        return np.asarray(finite_vector(row["ee_position_base_m"], 3, "ee_position_base_m")) + R @ offset


class ActionAdapter:
    """Track a diagnostic TCP setpoint; previewing a rejected action changes no state."""

    @classmethod
    def lab_reach(cls):
        from .policy import LAB_TCP_OFFSET_EE_M
        return cls.lab_task("reach", tcp_offset_ee_m=LAB_TCP_OFFSET_EE_M)

    @classmethod
    def lab_task(cls, task, *, tcp_offset_ee_m=None, pad_offsets_by_width_m=None):
        """Use the same measured EE geometry as the observation builder."""
        if mode(task) == "policy_controlled":
            if tcp_offset_ee_m is not None:
                raise ValueError("Dynamic gripper cannot use a fixed TCP offset")
            return cls(LAB_WORLD_FROM_BASE, policy_task=LAB_POLICY_IDS[task],
                       pads=PadCalibration(pad_offsets_by_width_m))
        if pad_offsets_by_width_m is not None:
            raise ValueError("Closed tasks require only a fixed EE offset")
        ee_from_tcp = np.eye(4)
        ee_from_tcp[:3, 3] = finite_vector(tcp_offset_ee_m, 3, "tcp_offset_ee_m")
        return cls(LAB_WORLD_FROM_BASE, ee_from_tcp=ee_from_tcp, policy_task=LAB_POLICY_IDS[task])

    def __init__(self, world_from_base, *, ee_from_tcp=None, policy_task=PUSH_TASK, diagnostic_goal_world_m=None,
                 pads=None):
        if (policy_task in DYNAMIC_POLICIES) != (pads is not None) or (pads and ee_from_tcp is not None):
            raise ValueError("Gripper mode and pad calibration disagree")
        self.pads = pads
        self.execution_task = None
        self.diagnostic_goal_world_m = diagnostic_goal_world_m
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
        self.last_dynamic_ee_target: XYZ | None = None

    def matches_geometry(self, request):
        if self.pads is not None:
            return request.pad_calibration_id == self.pads.calibration_id
        return self.tcp_offset_in_ee is not None and request.tcp_offset_ee_m == tuple(self.tcp_offset_in_ee)

    def tcp_position_base(self, ee_position: XYZ, ee_quaternion: Quaternion, width=None) -> XYZ | None:
        offset = self.pads.offset(width) if self.pads else self.tcp_offset_in_ee
        if offset is None:
            return None
        tcp = np.asarray(ee_position) + rotation_matrix_xyzw(ee_quaternion) @ offset
        if not np.isfinite(tcp).all():
            raise ValueError("measured TCP must be finite")
        return tuple(tcp.tolist())

    def _target_poses(self, target_world, orientation, width):
        target_base = transform_point(self.base_from_world, target_world)
        ee_target = None
        offset = self.pads.offset(width) if self.pads else self.tcp_offset_in_ee
        if offset is not None and orientation is not None:
            ee_target = tuple((target_base - rotation_matrix_xyzw(orientation) @ offset).tolist())
        if not np.isfinite(target_base).all() or (ee_target is not None and not np.isfinite(ee_target).all()):
            raise ValueError("candidate target must be finite")
        return tuple(target_base.tolist()), ee_target

    def preview(self, action, *, seed_tcp_world_m=None, measurement: RobotMeasurement | None = None,
                commanded_orientation=None, require_seed_in_bounds=False, allow_stationary=False,
                max_increment_m=None, dynamic_tcp_workspace=None) -> Candidate:
        raw = action_vector(action)
        if self.policy_task in LAB_POLICY_IDS.values() and not self.pads and raw[3] != LAB_GRIPPER_ACTION:
            raise ValueError("lab-v3 requires the fixed-closed gripper action")
        actual_ee = actual_tcp = width = None
        desired_orientation = self.held_ee_quaternion
        if desired_orientation is None and commanded_orientation is not None:
            desired_orientation = unit_quaternion(commanded_orientation, "commanded EE orientation")
        if measurement is not None:
            if not isinstance(measurement, RobotMeasurement) or not measurement.valid:
                raise ValueError("a valid robot measurement is required")
            actual_ee = measurement.ee_position_base_m
            desired_orientation = desired_orientation or measurement.ee_quaternion_base_xyzw
            width = measurement.gripper_width_m
            actual_tcp = self.tcp_position_base(actual_ee, measurement.ee_quaternion_base_xyzw, width)
        measured_reference = self.control.reference == "measured"
        bounds = _DYNAMIC_BOUNDS if self.pads is not None or self.policy_task == LAB_POLICY_IDS["button"] else _DEFAULT_BOUNDS
        seed = None if measured_reference else self.target_world_m
        if seed is None:
            if seed_tcp_world_m is None and actual_tcp is not None:
                seed_tcp_world_m = transform_point(self.world_from_base, actual_tcp)
            seed = np.asarray(seed_tcp_world_m, dtype=np.float64)
            if seed.shape != (3,) or not np.isfinite(seed).all():
                raise ValueError("measured TCP reference must be a finite policy-world XYZ")
            if require_seed_in_bounds and (np.any(seed < bounds[0]) or np.any(seed > bounds[1])):
                raise ValueError("measured TCP is outside the training target bounds")
        delta = raw[:3] * self.control.xyz_scale_m
        rate_limited = False
        if max_increment_m is not None and not measured_reference:
            length = np.linalg.norm(delta)
            rate_limited = length > max_increment_m
        reasons = ("target_increment_budget",) if rate_limited else ()
        increment = delta * (max_increment_m / length) if rate_limited else delta
        target_world, training_clipped = _integrate_target(seed, increment, bounds)
        if training_clipped:
            reasons += ("training_target_bounds",)
        if require_seed_in_bounds and not allow_stationary and np.array_equal(target_world, seed):
            raise ValueError("policy XYZ target does not advance inside the training bounds")
        target_base, ee_target = self._target_poses(target_world, desired_orientation, width)
        if self.pads is not None and dynamic_tcp_workspace is not None:
            # One EE target must work at every opening. Piecewise linear pad
            # interpolation attains its component extrema at table knots.
            rotation = rotation_matrix_xyzw(desired_orientation)
            offsets = self.pads.table[:, 1:] @ rotation.T
            lower, upper = dynamic_tcp_workspace
            # The physical box remains unchanged. Reserve tracking and braking
            # room on all six faces, in addition to the gripper opening span.
            lower = np.maximum(lower, DYNAMIC_TCP_BOUNDS[0])
            upper = np.minimum(upper, DYNAMIC_TCP_BOUNDS[1])
            hard_low = lower - offsets.min(axis=0)
            hard_high = upper - offsets.max(axis=0)
            low = hard_low + DYNAMIC_TCP_TARGET_MARGIN_M
            high = hard_high - DYNAMIC_TCP_TARGET_MARGIN_M
            if not np.all(low <= high):
                raise ValueError("No feasible TCP workspace across gripper openings")

            # Never use the margin rule to recover from a hard violation. Both
            # measured and held orientations must permit holding the current EE.
            actual = np.asarray(actual_ee)
            measured = rotation_matrix_xyzw(measurement.ee_quaternion_base_xyzw)
            measured_tcps = actual + self.pads.table[:, 1:] @ measured.T
            if not (np.all(measured_tcps >= lower) and np.all(measured_tcps <= upper)
                    and np.all(actual >= hard_low) and np.all(actual <= hard_high)):
                raise ValueError("Current EE is outside the dynamic TCP workspace")

            # Only an accepted EE target may anchor a face. Re-seeding the
            # limit from each measurement would ratchet it outward under lag.
            # On first entry without history, do not initiate a recovery move.
            previous = actual if self.last_dynamic_ee_target is None else self.last_dynamic_ee_target
            floor = np.minimum(low, np.maximum(actual, previous))
            ceiling = np.maximum(high, np.minimum(actual, previous))
            bounded = np.clip(ee_target, floor, ceiling)
            if not np.array_equal(bounded, ee_target):
                ee_target = tuple(bounded.tolist())
                tcp = bounded + rotation @ self.pads.offset(width)
                target_base = tuple(tcp.tolist())
                target_world = transform_point(self.world_from_base, tcp)
                reasons += ("dynamic_tcp_workspace",)
        gripper = float(raw[3])
        driver = 0.41 * (1 + gripper) if self.policy_task == PUSH_TASK else None
        return Candidate(tuple(raw.tolist()), tuple(delta.tolist()), tuple(target_world.tolist()), target_base,
                         gripper, driver, robotiq_rpr(gripper), training_clipped, actual_ee, actual_tcp, ee_target,
                         desired_orientation, target_rate_limited=bool(rate_limited),
                         target_limit_reasons=reasons)

    def accept(self, candidate: Candidate) -> None:
        if self.control.reference != "measured":
            self.target_world_m = candidate.accumulated_target_world_m
        if self.pads is not None:
            self.last_dynamic_ee_target = candidate.candidate_ee_target_base_m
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
