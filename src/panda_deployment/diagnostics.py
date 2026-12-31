"""Bounded episode accounting. Only consume snapshots, never a Robot or ROS handle."""
from collections import Counter, deque
from dataclasses import dataclass
import json
import logging
import math
from queue import Empty, Full, Queue
from threading import Thread
from typing import Optional, TYPE_CHECKING

from .perception.transforms import transform_point
from .lab_tasks import DYNAMIC_POLICIES, DYNAMIC_TCP_TARGET_MARGIN_M, HARDWARE_POLICIES, LAB_REACH_RADIUS_M, STREAM_POLICIES
from .control_protocol import LAB_REACH_TASK, REACH_TASKS, XYZ, episode_outcome
from .franky_motion import ActiveTargetError, ee_distances, orientation_error, translation_delta

if TYPE_CHECKING:
    from .action_adapter import Candidate


NEAR_FRACTION = 0.8
RESOLUTION_M = 0.0005
GOAL_RADIUS_M = 0.05
GAP_CODES = {"acceptance_gap_s", "observation_gap_s"}
INFO_CODES = GAP_CODES | {"target_over_limit_m", "target_stalled_m"}
SUMMARY_ONLY = {"measured_ee_speed_m_s", "tracking_near_limit_m", "target_near_limit_m",
                "tracking_growing_m", "moving_near_goal_m", "goal_reversals"}


class EventLog:
    """One bounded, best-effort log channel for the controller or Home process."""
    def __init__(self, logger):
        self.queue = Queue(maxsize=32)

        def consume():
            while True:
                event = self.queue.get()
                if event is None:
                    return
                try:
                    level = {"INFO": logging.INFO, "WARNING": logging.WARNING, "ERROR": logging.ERROR,
                             "FAULT": logging.ERROR}[event["severity"]]
                    if "event" in event and "session" in event:
                        details = " ".join(f"{key}={value}" for key, value in event.items()
                                           if key not in ("event", "session", "episode_start_ns", "severity",
                                                          "warning_code", "now_ns"))
                        logger.log(level, "Panda %s %s %s", event.get("warning_code", ""),
                                   event["event"], details)
                    else:
                        logger.log(level, "Panda %s", event)
                except Exception:
                    pass

        self.worker = Thread(target=consume, name="reach-diagnostics", daemon=True)
        self.worker.start()

    def send(self, event):
        try:
            self.queue.put_nowait(event)
            return True
        except Full:
            return False

    def close(self):
        # Only called after controller.stop(). Never block teardown on a log handler.
        if not self.send(None):
            try:
                self.queue.get_nowait()
            except Empty:
                pass
            self.send(None)
        self.worker.join(timeout=0.25)


class ReachWarnings:
    def __init__(self, emit, radius=GOAL_RADIUS_M, *, home=False):
        self.home = home
        self.radius = radius
        self.emit = emit
        self.stats = {}
        self.trends = dict(tracking="unknown", target="unknown", goal="unknown")
        self.tracking = deque(maxlen=5)
        self.targets = deque(maxlen=12)
        self.positions = deque(maxlen=7)
        self.target = self.last_anchor = self.last_goal_distance = None
        self.next_sample = 0

    def check(self, code, now, active, value, **context):
        s = self.stats.get(code)
        if not active:
            if s and not s["recovered"]:
                s.update(recovered=True, recovered_ns=now)
                if self.home or code not in SUMMARY_ONLY:
                    self.emit("INFO", "recovered", warning_code=code, now_ns=now)
            return
        if s is None:
            s = self.stats[code] = dict(first_seen_ns=now, last_seen_ns=now, occurrence_count=0,
                                        maximum_value=value, duration_s=0., recovered=True)
        s.update(context)
        new = s["recovered"]
        if not new:
            s["duration_s"] += (now - s["last_seen_ns"]) / 1e9
        s.update(last_seen_ns=now, maximum_value=max(value, s["maximum_value"]),
                 occurrence_count=s["occurrence_count"] + 1, recovered=False, recovered_ns=None)
        if not self.home and code in SUMMARY_ONLY:
            return
        if code in GAP_CODES:
            s["consecutive"] = 1 if new else s["consecutive"] + 1
        if new:
            level = "INFO" if code in INFO_CODES else "WARNING"
            event = "onset"
        elif code in GAP_CODES and s["consecutive"] == 3:
            level, event = "WARNING", "persistent"
        elif self.home and now - s["last_log_ns"] >= 5_000_000_000:
            level, event = "WARNING", "persistent"
        else:
            return
        s["last_log_ns"] = now
        self.emit(level, event, warning_code=code, now_ns=now, value=value, **context)

    def speed(self, sample, threshold):
        velocity = sample.estimated_cartesian_velocity_base
        if threshold is not None and velocity is not None:
            value = math.hypot(*velocity.linear_m_s)
            self.check("measured_ee_speed_m_s", sample.host_observed_monotonic_ns, value > threshold, value)

    def motion(self, now, tracking, remaining, target, limits):
        self.check("tracking_near_limit_m", now, tracking >= NEAR_FRACTION * limits.tracking_error_limit_m, tracking)
        self.check("target_near_limit_m", now, remaining >= NEAR_FRACTION * limits.target_error_limit_m, remaining)
        if self.target != target:
            self.target = target
            self.targets.clear()
            self.trends["target"] = "unknown"
            self.check("target_stalled_m", now, False, remaining)
        if now < self.next_sample:
            return
        self.next_sample = now + 50_000_000
        x = self.tracking
        x.append(tracking)
        if len(x) == x.maxlen:
            growing = x[-1] - x[0] > RESOLUTION_M and all(a < b for a, b in zip(x, list(x)[1:]))
            self.trends["tracking"] = ("growing" if growing else
                                       "stable" if max(x) - min(x) <= RESOLUTION_M else "variable")
            self.check("tracking_growing_m", now, growing, tracking)
        y = self.targets
        y.append((now, remaining))
        if len(y) >= 2:
            stalled = (now - y[0][0] >= 500_000_000 and remaining > RESOLUTION_M
                       and max(v for _, v in y) - min(v for _, v in y) <= RESOLUTION_M)
            self.trends["target"] = ("stalled" if stalled else "decreasing"
                                     if y[0][1] - remaining > RESOLUTION_M else "unknown")
            self.check("target_stalled_m", now, stalled, remaining)

    def action(self, now, previous, anchor, period, request):
        if previous is not None:
            self.check("acceptance_gap_s", now, now - previous > 1.5 * period, (now - previous) / 1e9)
        if anchor is not None and self.last_anchor is not None:
            gap = anchor - self.last_anchor
            self.check("observation_gap_s", now, gap > 1.5 * period, gap / 1e9)
        self.last_anchor = anchor
        if request is None or request.goal is None:
            return
        tcp = request.execution_tcp
        distance = math.dist(tcp, request.goal)
        near = distance <= self.radius
        approaching = self.last_goal_distance is not None and self.last_goal_distance - distance > RESOLUTION_M
        self.last_goal_distance = distance
        if not near:
            self.positions.clear()
        else:
            self.positions.append(tcp)
        deltas = [tuple(b - a for a, b in zip(p, q)) for p, q in zip(self.positions, list(self.positions)[1:])]
        moving = len(deltas) >= 4 and all(math.hypot(*v) > RESOLUTION_M for v in deltas)
        reversals = sum(sum(a*b for a, b in zip(p, q)) < 0 for p, q in zip(deltas, deltas[1:]))
        oscillating = moving and reversals >= 2
        self.trends["goal"] = ("oscillating" if oscillating else "moving_near_goal" if moving
                               else "near" if near else "approaching" if approaching else "outside")
        self.check("moving_near_goal_m", now, moving, sum(math.hypot(*v) for v in deltas))
        self.check("goal_reversals", now, oscillating, reversals)


def configuration_summary(limits, execution_mode):
    """Allowlist effective fields. Never serialize the raw file or environment."""
    d = limits.dynamics
    values = dict(
        configuration_source=limits.configuration_source, configuration_path=limits.configuration_path,
        execution_mode=execution_mode, warning_ratio=NEAR_FRACTION,
        workspace_min_base_m=limits.workspace_min, workspace_max_base_m=limits.workspace_max,
        existing_uniform_torque_threshold_nm=limits.torque_threshold,
        existing_uniform_force_threshold_n=limits.force_threshold,
        effective_state_age_ns=limits.state_age_ns, motion_timeout_s=None if execution_mode == "action-task" else limits.timeout,
        measured_ee_speed_limit_m_s=limits.max_speed,
        dynamics_source=d.source, configured_velocity_m_s=d.velocity_m_s,
        configured_acceleration_m_s2=d.acceleration_m_s2, configured_jerk_m_s3=d.jerk_m_s3,
        relative_dynamics_factor=d.factors, theoretical_planner_axis_limits_si=d.planner_axis_limits,
    )
    if execution_mode == "action-task":
        values["stream_orientation_limit_deg"] = round(math.degrees(limits.stream_orientation_limit_rad), 6)
    if getattr(limits, "dynamic_tcp_workspace", None) is not None:
        values["dynamic_tcp_target_margin_m"] = DYNAMIC_TCP_TARGET_MARGIN_M
    if limits.tcp_workspace is not None:
        values["tcp_workspace_min_base_m"], values["tcp_workspace_max_base_m"] = limits.tcp_workspace
    if limits.measured_ee_speed_warning_m_s is not None:
        values["measured_ee_speed_warning_m_s"] = limits.measured_ee_speed_warning_m_s
    if limits.planning_speed_warning:
        values["planning_speed_warning"] = limits.planning_speed_warning
    for name in ("tracking", "target"):
        limit = getattr(limits, name + "_error_limit_m")
        values[name + "_error_limit_m"] = limit
        values[name + "_error_limit_mm"] = limit * 1000
        values[name + "_warning_threshold_m"] = NEAR_FRACTION * limit
        values[name + "_warning_threshold_mm"] = NEAR_FRACTION * limit * 1000
    return values


def distance(a, b):
    return math.dist(a, b) if a is not None and b is not None else None


def position_metrics(measured, commanded, target, active, previous_commanded, tcp_world, goal_world):
    """EE vectors share Base. Only TCP and the optional task goal share policy world."""
    return dict(
        requested_target_distance_m=distance(measured, target),
        planning_gap_m=distance(commanded, target),
        planned_trajectory_displacement_m=distance(previous_commanded, commanded),
        measured_tracking_error_m=distance(measured, commanded),
        active_target_distance_m=distance(measured, active),
        task_goal_distance_m=distance(tcp_world, goal_world),
    )


@dataclass(frozen=True)
class ReachRequest:
    """One pre-admission snapshot. No target here implies permission to move."""
    sequence: int
    candidate: "Candidate"
    observation_tcp: list
    execution_tcp: list
    commanded_ee: XYZ
    goal: Optional[XYZ]
    active_before: Optional[XYZ]
    previous_commanded: Optional[XYZ]
    sample_interval_s: Optional[float]

    def fields(self):
        c = self.candidate
        delta = c.delta_policy_world_m
        return dict(
            sequence=self.sequence, action=c.raw_action, observation_tcp_world_m=self.observation_tcp,
            execution_tcp_world_m=self.execution_tcp,
            raw_target_world_m=[x + d for x, d in zip(self.observation_tcp, delta)],
            rebased_target_world_m=[x + d for x, d in zip(self.execution_tcp, delta)],
            raw_requested_distance_m=math.hypot(*delta),
            adapted_target_world_m=c.accumulated_target_world_m,
            adapted_target_ee_base_m=c.candidate_ee_target_base_m,
            measured_ee_base_m=c.actual_ee_base_m, commanded_ee_base_m=self.commanded_ee,
            training_clipped=c.training_target_clipped, local_goal_world_m=self.goal,
            active_before_ee_base_m=self.active_before,
            previous_commanded_ee_base_m=self.previous_commanded,
            commanded_sample_interval_s=self.sample_interval_s,
            **position_metrics(c.actual_ee_base_m, self.commanded_ee, c.candidate_ee_target_base_m,
                               self.active_before, self.previous_commanded, self.execution_tcp, self.goal),
        )


def event_category(code):
    if code in ("expired_or_unknown_xyz_state", "expired_or_future_command", "arm_window_expired"):
        return "expired_action"
    if code == "tracking_error_limit":
        return "tracking_error"
    if code == "motion_completion_timeout":
        return "motion_timeout"
    if code in ("task_step_limit", "task_success", "completed"):
        return "normal_completion"
    if code == "stop_requested":
        return "controlled_stop"
    if code in ("backend_apply_failed", "backend_state_failed", "invalid_or_stale_robot_state",
                "sdk_motion_error", "motion_supervision_failed", "backend_motion_check_failed") or (
            code and code.startswith(("robotiq_", "controlled_stop_"))):
        return "hardware_fault"
    return "task_failure"


def severity(code, category):
    if category in ("hardware_fault", "tracking_error", "active_target_error", "authorization_drift") or (
            code == "xyz_action_sender_disconnected"):
        return "FAULT"
    if category in ("normal_completion", "controlled_stop"):
        return "INFO"
    return "ERROR"


def geometry(measured, commanded, target, budget_limit):
    if measured is not None and commanded is not None and target is not None:
        distances = ee_distances(measured, commanded, target)
        budget = math.hypot(*translation_delta(target, commanded)) + distances["measured_to_commanded_ee_m"]
    else:
        distances = dict(measured_to_commanded_ee_m=distance(measured, commanded),
                         commanded_to_target_ee_m=distance(commanded, target),
                         measured_to_target_ee_m=distance(measured, target))
        budget = None
    return dict(**distances, combined_translation_budget_m=budget,
                remaining_translation_budget_m=budget_limit - budget if budget is not None and budget_limit is not None else None)


def _seconds(end, start):
    return (end - start) / 1e9 if end is not None and start is not None else None


def _rate(count, first, last):
    return (count - 1) * 1e9 / (last - first) if count > 1 and last > first else None


def log_motion_event(logger, phase, sample, raw, level, details, history):
    measured_twist = getattr(sample, "estimated_cartesian_velocity_base", None)
    snapshot = {
        "robot_mode": getattr(sample, "robot_mode", None),
        "current_errors": getattr(sample, "current_errors", None),
        "last_motion_errors": getattr(sample, "last_motion_errors", None),
        "q_rad": getattr(sample, "joint_positions_rad", None),
        "measured_dq_rad_s": getattr(sample, "joint_velocities_rad_s", None),
        "commanded_dq_rad_s": getattr(raw, "dq_d", None),
        "commanded_ddq_rad_s2": getattr(raw, "ddq_d", None),
        "measured_ee_twist": (measured_twist.linear_m_s + measured_twist.angular_rad_s
                              if measured_twist is not None else None),
        "commanded_ee_twist": getattr(raw, "O_dP_EE_c", None),
        "commanded_ee_acceleration": getattr(raw, "O_ddP_EE_c", None),
        **details,
    }
    history.append(dict(phase=phase, **snapshot))
    if phase not in ("interrupt", "complete") or level >= logging.ERROR:
        logger.log(level, "Franky termination %s %s", phase, snapshot)


def dynamic_tcp_snapshot(limits, sample, gripper, now, *, policy=None):
    """Describe the measured EE at feedback width and at the tightest pad knot."""
    from .action_adapter import PadCalibration
    from .gripper import gripper_width
    from .perception.transforms import rotation_matrix_xyzw

    pads = PadCalibration(limits.pad_offsets_by_width_m)
    rotation = rotation_matrix_xyzw(sample.ee_quaternion_base_xyzw)
    low, high = limits.dynamic_tcp_workspace

    def describe(width):
        tcp = sample.ee_position_base_m + rotation @ pads.offset(width)
        clearance, axis, face = min(
            (float(gap), axis, face)
            for axis, value, lo, hi in zip("xyz", tcp, low, high)
            for gap, face in ((value - lo, "min"), (hi - value, "max"))
        )
        return dict(width_m=float(width), tcp_base_m=tcp.tolist(), nearest_axis=axis,
                    nearest_face=face, clearance_mm=clearance * 1000,
                    violation_axis=axis if clearance < 0 else None,
                    violation_mm=max(0., -clearance * 1000))

    width = gripper_width(gripper, now, dynamic=True, policy=policy)
    worst = min((describe(w) for w in pads.table[:, 0]), key=lambda r: r["clearance_mm"])
    return dict(feedback_width=describe(width) if width is not None else None,
                worst_opening=worst, target_margin_mm=1000 * DYNAMIC_TCP_TARGET_MARGIN_M)


class EpisodeDiagnostics:
    """One bounded summary per authorization. No per-tick logging or history."""

    def __init__(self):
        self.events = self.period_ns = self.geometry_adapter = None
        self.secondary = []
        self.begin(None, None, None, None, None, None)
        self.open = False

    def begin(self, session, start, mode, policy, authorized, origin):
        self.open = True
        self.session, self.start, self.mode = session, start, mode
        self.policy, self.authorized, self.origin = policy, authorized, origin
        self.received_actions = 0
        self.accepted = self.rejected = self.submissions = 0
        self.first = self.last = self.first_move = self.last_move = None
        self.motion_start = self.final_deadline = None
        self.sequence = self.requested = self.active = self.previous = self.anchor = None
        self.failure = self.sdk_exception = self.rejection = None
        self.submission_tcp = self.failed_check = None
        self.secondary.clear()
        self.reach_request = self.accepted_reach = None
        self.previous_commanded = self.sample_interval_s = None
        self.failure_category = self.rejection_category = None
        self.action_events = Counter()
        self.reversal_count = 0
        self.reversing = False
        self.reversal_peak_m = None
        self.response_count = 0
        self.response_sums = [0.] * 5
        self.window_geometry = self.window_due_ns = None
        self.stop_feedback = None
        self.final_gripper = None
        self.termination_events = deque(maxlen=16)
        self.opening_event = None
        self.gripper_events = deque(maxlen=1024)
        self.gripper_feedback = deque(maxlen=4096)
        self.echo_count = self.echo_over_period = 0
        self.last_echo_ns = None
        self.after_echo_ns = self.after_echo_count = 0
        self.echo_sum_ms = self.echo_max_ms = self.peak_tracking_m = 0.
        self.final_submitted = self.final_joined = self.final_idle = self.endpoint_geometry = None
        self.first_inside_step = self.final_timeout_phase = None
        self.warning_events = self.dropped_events = self.diagnostic_errors = 0
        self.is_reach = mode == "action-task" and policy in REACH_TASKS
        self.warnings = (ReachWarnings(self.event, LAB_REACH_RADIUS_M if policy == LAB_REACH_TASK else .05)
                         if self.is_reach or (mode == "action-task" and policy in HARDWARE_POLICIES) else None)
        if self.is_reach:
            self.event("INFO", "authorized", steps=authorized)

    def record_final_grip(self, sample, now, phase, issue, grip_sent, grip_sent_ns, task_settings, last_message_ns):
        from .gripper import gripper_problem

        info = sample if isinstance(sample, dict) else {}
        entry = dict(phase=phase, rPR=grip_sent, sent_ns=grip_sent_ns,
                     command=dict(rACT=1, rGTO=1, rATR=0, rPR=grip_sent, rSP=task_settings[0], rFR=task_settings[1]),
                     feedback_ns=info.get("host_observed_monotonic_ns"),
                     registers=info.get("registers"), problem=gripper_problem(sample),
                     elapsed_ms=(now - last_message_ns) / 1e6, issue=issue)
        previous = self.final_gripper
        if not previous or (phase, entry["feedback_ns"], issue) != (
                previous["phase"], previous["feedback_ns"], previous["issue"]):
            self.event("INFO", "robotiq_final", **entry)
        self.final_gripper = entry

    def event(self, level, event, **fields):
        try:
            if self.open and event in ("robotiq_sent", "robotiq_ack", "robotiq_echo_lost",
                                       "robotiq_ack_timeout", "robotiq_waiting_for_echo"):
                self.gripper_events.append(dict(event=event, **fields))
            if event == "robotiq_ack" and self.open:
                delay = fields["ack_ms"]
                self.echo_count += 1
                self.echo_sum_ms += delay
                self.echo_max_ms = max(self.echo_max_ms, delay)
                self.last_echo_ns = fields.get("feedback_ns")
                if self.period_ns and delay * 1e6 > self.period_ns:
                    self.echo_over_period += 1
            elif event == "robotiq_sent" and self.last_echo_ns is not None:
                self.after_echo_ns += fields["sent_ns"] - self.last_echo_ns
                self.after_echo_count += 1
                self.last_echo_ns = None
            if self.open and level == "WARNING":
                self.warning_events += 1
            # Keep gripper accounting and contact traces independent of console verbosity.
            if level == "INFO" and event in ("robotiq_sent", "robotiq_ack", "robotiq_opening", "robotiq_final"):
                return
            if self.events is None:
                return
            if not self.events.send(dict(severity=level, event=event, session=self.session,
                                         episode_start_ns=self.start, **fields)):
                self.dropped_events += 1
        except Exception:
            self.diagnostic_errors += 1

    def record_opening(self, now, sample, width):
        stamp = sample.get("host_observed_monotonic_ns")
        if self.opening_event and (self.opening_event["feedback_ns"], self.opening_event["width_m"]) == (stamp, width):
            return
        missing = self.opening_event is not None and self.opening_event["width_m"] is None
        self.opening_event = dict(feedback_ns=stamp, age_ms=(now - stamp) / 1e6 if stamp is not None else None,
                                  registers=sample.get("registers"), width_m=width, problem=sample.get("problem"))
        if width is None and not missing:
            self.event("WARNING", "robotiq_opening", **self.opening_event)
        elif width is not None and missing:
            self.event("INFO", "robotiq_feedback_recovered", width_m=width)

    def lab_warnings(self, sample, commanded, limits, contacts, *, origin=None, start=None, target=None, trends=False):
        """Telemetry only. The caller has already enforced robot and workspace interlocks."""
        if not self.open or not self.warnings:
            return
        try:
            now = sample.host_observed_monotonic_ns
            check = self.warnings.check
            for field in ("joint_contact", "cartesian_contact"):
                axes = contacts.get(field, [])
                check(field, now, bool(axes), len(axes), axes=axes)
            velocity = sample.estimated_cartesian_velocity_base
            if velocity is not None:
                speed = math.hypot(*velocity.linear_m_s)
                check("speed_over_limit_m_s", now, speed > limits.max_speed, speed, threshold=limits.max_speed)
            actual = sample.ee_position_base_m
            tracking = math.dist(actual, commanded)
            check("tracking_over_limit_m", now, tracking > limits.tracking_error_limit_m, tracking,
                  threshold=limits.tracking_error_limit_m)
            if origin is not None:
                drift = math.dist(actual, origin)
                check("origin_drift_m", now, drift > limits.initial_displacement_limit_m, drift,
                      threshold=limits.initial_displacement_limit_m)
            if start is not None and target is not None:
                angle = orientation_error(sample.ee_quaternion_base_xyzw, start.ee_quaternion_base_xyzw)
                check("rotation_over_limit_deg", now, angle > limits.stream_orientation_limit_rad + 1e-12,
                      math.degrees(angle), threshold=math.degrees(limits.stream_orientation_limit_rad))
                remaining = math.dist(actual, target)
                check("target_over_limit_m", now, remaining > limits.target_error_limit_m, remaining,
                      threshold=limits.target_error_limit_m)
                if trends:
                    self.reversal_sample(remaining)
                    self.warnings.motion(now, tracking, remaining, target, limits)
        except Exception:
            self.diagnostic_errors += 1

    def reversal_sample(self, remaining):
        if self.reversing:
            self.reversal_peak_m = max(self.reversal_peak_m or 0., remaining)

    def skipped(self, now, skipped):
        if self.open and self.is_reach:
            try:
                self.warnings.check("duplicate_or_out_of_order", now, skipped, 1)
            except Exception:
                self.diagnostic_errors += 1

    def request(self, sequence, target=None, anchor=None):
        self.sequence, self.requested, self.anchor = sequence, target, anchor
        self.previous = self.active
        self.rejection = self.failed_check = None
        if target is None:
            self.submission_tcp = self.reach_request = None

    def observe_command(self, previous_commanded, previous, sample, speed_warning=None, *, commanded=None):
        try:
            self.previous_commanded = previous_commanded
            self.sample_interval_s = _seconds(sample.host_observed_monotonic_ns,
                                              getattr(previous, "host_observed_monotonic_ns", None))
            if self.policy in DYNAMIC_POLICIES and commanded is not None:
                self.peak_tracking_m = max(self.peak_tracking_m, math.dist(sample.ee_position_base_m, commanded))
            if self.warnings and speed_warning is not None:
                self.warnings.speed(sample, speed_warning)
        except Exception:
            self.diagnostic_errors += 1

    def record_reach(self, candidate, reply, commanded, goal):
        self.reach_request = ReachRequest(
            self.sequence, candidate, reply["observation_tcp_world_m"], reply["submission_tcp_world_m"],
            commanded, goal, self.active, self.previous_commanded, self.sample_interval_s,
        )

    def _response(self, before, after, now):
        """Compare a submitted target with the next accepted sample, not the next target."""
        try:
            start = before.candidate.actual_ee_base_m
            end = after.candidate.actual_ee_base_m
            target = before.candidate.candidate_ee_target_base_m
            values = ((now - self.last) / 1e6, math.dist(start, target),
                      math.dist(before.commanded_ee, after.commanded_ee),
                      math.dist(start, end), math.dist(end, target))
            self.response_sums = [a + b for a, b in zip(self.response_sums, values)]
            self.response_count += 1
        except Exception:
            self.diagnostic_errors += 1

    def endpoint(self, sample):
        """Local reference only, from the post-join Idle or confirmed stop sample."""
        if sample is not None and sample.robot_mode == "Idle":
            self.endpoint_geometry = self.geometry(sample)

    def geometry(self, sample):
        adapter = self.geometry_adapter
        if adapter is None or sample is None:
            return
        try:
            tcp = adapter.tcp_position_base(sample.ee_position_base_m, sample.ee_quaternion_base_xyzw)
            goal = adapter.diagnostic_goal_world_m
            if tcp is None or goal is None:
                return
            world = transform_point(adapter.world_from_base, tcp)
            gap = math.dist(world, goal)
            if math.isfinite(gap):
                return dict(robot_time_ms=sample.robot_time_ms, tcp_world_m=world.tolist(),
                            local_goal_world_m=goal, distance_m=gap, inside_radius=gap <= self.warnings.radius)
        except Exception:
            self.diagnostic_errors += 1

    def lifecycle(self, reason, now=None):
        budget = _seconds(self.final_deadline, self.last)
        return dict(
            steps_exhausted=self.accepted == self.authorized if self.authorized is not None else None,
            finite_finalization_started=self.final_deadline is not None,
            final_timeout_phase=self.final_timeout_phase,
            final_budget_s=budget, final_motion_submitted=self.final_submitted,
            final_sdk_joined_before_stop=self.final_joined,
            final_idle_before_stop=self.final_idle,
            normal_step_limit_end=reason == "task_step_limit",
            episode_outcome=episode_outcome("stopped" if reason in ("task_step_limit", "stop_requested")
                                            else "failed", reason),
            window_due_ns=self.window_due_ns,
            window_offset_ms=(now-self.window_due_ns)/1e6 if self.window_due_ns is not None and now else None,
            window_geometry=self.window_geometry,
            local_radius_m=self.warnings.radius,
            first_inside_at_accepted_input=self.first_inside_step,
            idle_geometry=self.endpoint_geometry,
            task_success=None,
        )

    def stop_observation(self, start, end, requested_ns):
        """Already confirmed feedback only. No observation inside the SDK join gap."""
        try:
            if start is None or end.robot_time_ms <= start.robot_time_ms:
                return
            self.stop_feedback = dict(
                start_robot_ms=start.robot_time_ms, idle_robot_ms=end.robot_time_ms,
                pre_sample_age_ms=(requested_ns-start.host_observed_monotonic_ns)/1e6,
                to_idle_sample_ms=(end.host_observed_monotonic_ns-requested_ns)/1e6,
                before_ee_m=start.ee_position_base_m, idle_ee_m=end.ee_position_base_m,
                net_m=math.dist(start.ee_position_base_m, end.ee_position_base_m),
                peak_excursion_m=None)
        except Exception:
            self.diagnostic_errors += 1

    def accept(self, now, advance):
        self.active = self.requested
        before, after = self.accepted_reach, self.reach_request
        self.reversing = bool(before and after and sum(
            x * y for x, y in zip(before.candidate.delta_policy_world_m, after.candidate.delta_policy_world_m)
        ) < 0)
        if self.is_reach and before and after:
            self._response(before, after, now)
        self.reversal_count += int(self.reversing)
        self.accepted_reach = after
        self.accepted += 1
        if self.first is None:
            self.first = now
        if self.warnings and self.period_ns:
            if self.accepted == 1:
                self.event("INFO", "first_action_accepted", sequence=self.sequence)
            try:
                if (self.is_reach and self.first_inside_step is None and after and after.goal is not None
                        and math.dist(after.execution_tcp, after.goal) <= self.warnings.radius):
                    self.first_inside_step = self.accepted
                self.warnings.action(now, self.last, self.anchor, self.period_ns, after if self.is_reach else None)
            except Exception:
                self.diagnostic_errors += 1
        self.last = now
        if advance:
            self.submissions += 1
            if self.first_move is None:
                self.first_move = now
            self.last_move = now

    def reject(self, reason, category=None):
        self.rejected += 1
        self.rejection = reason
        if category is None:
            if reason == "tracking_error_limit":
                category = "tracking_error"
            elif self.failed_check:
                category = "target_validation_failure"
            elif reason in ("expired_or_unknown_xyz_state", "expired_or_future_command", "arm_window_expired",
                            "backend_apply_failed", "invalid_or_stale_robot_state", "stop_requested"):
                category = event_category(reason)
            else:
                category = "invalid_action"
        self.rejection_category = category
        self.action_events[category] += 1
        if self.is_reach:
            self.event(severity(reason, category), "action_rejected", reason=reason, category=category)

    def fail(self, code, reason=None, *, sdk=False, category=None):
        if not self.open:
            return
        if isinstance(reason, ActiveTargetError):
            category = "active_target_error"
        if isinstance(reason, BaseException):
            try:
                reason = repr(reason) if sdk else str(reason)
            except Exception:
                reason = type(reason).__name__
        if sdk and self.sdk_exception is None:
            self.sdk_exception = reason
        if code in ("command_rejected", "task_action_rejected"):
            category = category or self.rejection_category
        category = category or event_category(code)
        if self.failure is None:
            self.failure = (code, reason or code)
            self.failure_category = category
        elif (self.failure[0] != code and len(self.secondary) < 8
              and (not self.is_reach or not any(item["code"] == code for item in self.secondary))):
            self.secondary.append(dict(code=code, reason=reason or code, category=category))

    def _reach_fields(self, limits, active_geometry):
        accepted = self.accepted_reach
        keys = ("interval_ms", "requested_m", "commanded_m", "measured_m", "remaining_m")
        means = {k: v / self.response_count for k, v in zip(keys, self.response_sums)} if self.response_count else None
        return dict(
            response_intervals=self.response_count, mean_response=means,
            reach_request=self.reach_request.fields() if self.reach_request else None,
            last_accepted_target_world_m=accepted.candidate.accumulated_target_world_m if accepted else None,
            last_accepted_sequence=accepted.sequence if accepted else None,
            submitted_dynamics_factors=limits.dynamics.factors if self.submissions else None,
            authorized_envelope=dict(
                origin_ee_base_m=self.origin, workspace_min_base_m=limits.workspace_min,
                workspace_max_base_m=limits.workspace_max,
                translation_budget_m=None if self.mode == "action-task" else limits.translation_budget_m,
                initial_displacement_limit_m=limits.initial_displacement_limit_m,
                tracking_error_limit_m=limits.tracking_error_limit_m,
                target_error_limit_m=limits.target_error_limit_m,
            ),
            measured_tracking_error_m=active_geometry["measured_to_commanded_ee_m"],
            active_target_distance_m=active_geometry["measured_to_target_ee_m"],
        )

    def emit(self, logger, *, now, timestamp, sample, raw, commanded, gripper, limits,
             submitted_target, stage, reason, status, stop_requested, stop_confirmed, archive=False):
        if not self.open:
            return
        self.open = False
        try:
            measured = getattr(sample, "ee_position_base_m", None)
            velocity = getattr(sample, "estimated_cartesian_velocity_base", None)
            registers = gripper.get("registers", {}) if isinstance(gripper, dict) else {}
            budget_limit = (None if self.mode == "action-task" and self.policy in (*REACH_TASKS, *STREAM_POLICIES)
                            else getattr(limits, "translation_budget_m", None))
            dynamics = getattr(limits, "dynamics", None)
            age = _seconds(now, getattr(sample, "host_observed_monotonic_ns", None))
            elapsed = _seconds(now, self.start)
            code, detail = self.failure or (None, None)
            requested_geometry = geometry(measured, commanded, self.requested, budget_limit)
            active_geometry = (requested_geometry if self.active is self.requested
                               else geometry(measured, commanded, self.active, budget_limit))
            row = dict(
                episode_id=f"{self.session}/{self.start}", controller_session_id=self.session,
                configuration_source=getattr(limits, "configuration_source", None),
                configuration_path=getattr(limits, "configuration_path", None),
                execution_mode=self.mode, policy_task=self.policy, timestamp=timestamp,
                elapsed_time_s=elapsed, episode_elapsed_s=elapsed, action_sequence=self.sequence,
                authorized_step_count=self.authorized, accepted_action_count=self.accepted,
                rejected_action_count=self.rejected, arm_submission_count=self.submissions,
                measured_ee_position=measured, commanded_ee_position=commanded,
                requested_target_ee_position=self.requested, active_target_ee_position=self.active,
                last_submitted_target_ee_position=submitted_target, submission_tcp_base_m=self.submission_tcp,
                failed_check=self.failed_check,
                previous_target_ee_position=self.previous, initial_authorized_ee_position=self.origin,
                translation_budget_m=budget_limit, **requested_geometry,
                action_reversals=self.reversal_count, reversal_peak_target_distance_m=self.reversal_peak_m,
                reversal_target_margin_m=(limits.target_error_limit_m - self.reversal_peak_m
                                          if self.reversal_peak_m is not None else None),
                active_geometry=active_geometry,
                actual_ee_speed_m_s=math.hypot(*velocity.linear_m_s) if velocity is not None else None,
                measured_ee_speed_limit_m_s=getattr(limits, "max_speed", None),
                configured_max_speed_m_s=getattr(dynamics, "velocity_m_s", None),
                configured_max_acceleration_m_s2=getattr(dynamics, "acceleration_m_s2", None),
                configured_max_jerk_m_s3=getattr(dynamics, "jerk_m_s3", None),
                relative_dynamics_factor=getattr(dynamics, "factors", None),
                dynamics_configuration_source=getattr(dynamics, "source", None),
                approved_dynamics=getattr(dynamics, "approved", None),
                theoretical_planner_axis_limits_si=getattr(dynamics, "planner_axis_limits", None),
                action_age_ms=None, action_state_age_ms=(now - self.anchor) / 1e6 if self.anchor is not None else None,
                robot_state_age_ms=age * 1000 if age is not None else None,
                time_since_last_accepted_action_ms=(now - self.last) / 1e6 if self.last is not None else None,
                motion_elapsed_s=_seconds(now, self.motion_start),
                remaining_motion_deadline_s=None,
                remaining_finalization_deadline_s=_seconds(self.final_deadline, now),
                observed_action_acceptance_hz=_rate(self.accepted, self.first, self.last),
                observed_arm_submission_hz=_rate(self.submissions, self.first_move, self.last_move),
                robot_mode=getattr(sample, "robot_mode", None), current_errors=getattr(sample, "current_errors", None),
                last_motion_errors=getattr(sample, "last_motion_errors", None),
                gripper_status=registers.get("gOBJ"), gripper_fault=registers.get("gFLT"),
                termination_stage=stage, termination_reason=reason, termination_events=list(self.termination_events),
                primary_failure_code=code, primary_failure_reason=detail, rejection_reason=self.rejection,
                secondary_failure_reason=self.secondary[0]["code"] if self.secondary else None,
                secondary_failures=self.secondary, sdk_exception=self.sdk_exception,
                stop_requested=stop_requested, stop_confirmed=stop_confirmed, final_controller_state=status,
            )
            row.update(
                termination_category=self.failure_category or event_category(reason),
                last_rejection_category=self.rejection_category,
                action_event_counts=dict(self.action_events),
            )
            if self.policy in DYNAMIC_POLICIES:
                # Use one window so received = accepted + discarded, including
                # requests overwritten or left pending at the episode boundary.
                received = self.received_actions
                discarded = max(0, received - self.accepted)
                row["action_flow"] = dict(
                    window_s=elapsed, received=received, discarded=discarded, accepted=self.accepted,
                    received_hz=received / elapsed if elapsed else None,
                    discarded_hz=discarded / elapsed if elapsed else None,
                    accepted_hz=self.accepted / elapsed if elapsed else None)
                row["final_gripper"] = self.final_gripper
                row["last_opening_event"] = self.opening_event
                row["dynamic_timing"] = dict(
                    policy_hz=1e9 / self.period_ns if self.period_ns else None,
                    echo_count=self.echo_count, echo_over_period=self.echo_over_period,
                    mean_ack_ms=self.echo_sum_ms / self.echo_count if self.echo_count else None,
                    max_ack_ms=self.echo_max_ms if self.echo_count else None,
                    mean_echo_to_next_send_ms=(self.after_echo_ns / self.after_echo_count / 1e6
                                               if self.after_echo_count else None),
                    pre_echo_skips=0)
                row["peak_tracking_error_m"] = self.peak_tracking_m
                row["stop_feedback"] = self.stop_feedback if stop_requested and stop_confirmed else None
                row["dynamic_tcp"] = None
                if sample is not None:
                    try:
                        row["dynamic_tcp"] = dynamic_tcp_snapshot(limits, sample, gripper, now, policy=self.policy)
                    except Exception:
                        self.diagnostic_errors += 1
                row["diagnostic_errors"] = self.diagnostic_errors
            if self.warnings:
                row.update(warning_summary=self.warnings.stats, warning_events=self.warning_events,
                           trends=self.warnings.trends,
                           dropped_events=self.dropped_events, diagnostic_errors=self.diagnostic_errors)
            if self.is_reach:
                row["reach_lifecycle"] = self.lifecycle(reason, now)
                row["stop_feedback"] = self.stop_feedback if stop_requested and stop_confirmed else None
                level = severity(code or reason, row["termination_category"])
                for item in self.secondary:
                    item["severity"] = severity(item["code"], item["category"])
                row.update(severity=level,
                           episode_severity="FAULT" if any(item["severity"] == "FAULT" for item in self.secondary)
                           else level)
            if self.reach_request or self.accepted_reach:
                row.update(self._reach_fields(limits, active_geometry))
            for field in ("joint_contact", "cartesian_contact", "joint_collision", "cartesian_collision"):
                value = getattr(raw, field, None)
                row[field] = list(value) if value is not None else None
            level = logging.WARNING if code else logging.INFO
            if row.get("episode_severity") in ("ERROR", "FAULT"):
                level = logging.ERROR
            payload = json.dumps(row, allow_nan=False, default=str)
            logger.log(logging.DEBUG if archive else level, "Panda episode %s", payload)
            return payload
        except Exception:
            # Even a failing log handler must not affect controller state or error propagation.
            return
