"""One supervised old-MA Cartesian Home, independent of ROS and the gripper."""
from collections import deque
import json
import math
import time
from dataclasses import dataclass, replace

from .lab_tasks import TASKS, start_xyzw
from .control_protocol import finite_vector
from .franky_motion import (
    STATIONARY_JOINT_RAD_S, LAB_HOME_EE, LAB_REACH_FACTOR, ORIENTATION_TOLERANCE_RAD, POLL_S, check_sample_timing, check_motion_safety, reference_pose,
    confirm_home_stop, orientation_error, planner_at_rest, stationary_issue, wrist_twist_quiet,
)
from .franky_readonly import FrankyReadOnlyBackend

HOME = LAB_HOME_EE
DIRECT_HOME_START_LIMIT_DEG = 5
WRIST_START_TOLERANCE_RAD = .005
WRIST_JOINT_ENDPOINT_RAD = .005
XYZW = (0.0, 0.0, 0.0, 1.0)
# Recorded old MA flange-to-EE frame in libfranka column-major order.
C = math.sqrt(0.5)
MA_F_T_EE = (C, -C, 0, 0, -C, -C, 0, 0, 0, 0, -1, 0, 0, 0, .1034, 1)


@dataclass(frozen=True)
class HomePoseLimits:
    """Start/arrival checks independent of any move back to Home."""
    max_angular_speed_rad_s: float
    home_tolerance_m: float
    home_tolerance_rad: float
    wrist_factor: float = .003
    wrist_angular_limit_rad_s: float = .016
    measured_j7_limit_rad_s: float = .016
    measured_j1_j6_limit_rad_s: float = STATIONARY_JOINT_RAD_S
    wrist_path_tolerance_deg: float = .5

    def for_wrist_start(self):
        # The vertical-tool prerequisite is independent of Home arrival accuracy.
        return replace(self, home_tolerance_rad=min(self.home_tolerance_rad, WRIST_START_TOLERANCE_RAD))

    def matches_pose(self, position, orientation, expected_xyzw, *, wrist_path=False):
        tolerance = math.radians(self.wrist_path_tolerance_deg) if wrist_path else self.home_tolerance_rad
        return (math.dist(position, HOME) <= self.home_tolerance_m
                and orientation_error(orientation, expected_xyzw) <= tolerance + 1e-12)

    def at_home(self, sample, command, orientation, *, expected_xyzw=XYZW):
        return (self.matches_pose(sample.ee_position_base_m, sample.ee_quaternion_base_xyzw, expected_xyzw)
                and self.matches_pose(command, orientation, expected_xyzw))

# Pose tolerances used for direct Home and pre-submission drift checks.
MA_START = HomePoseLimits(max_angular_speed_rad_s=.016, home_tolerance_m=.001, home_tolerance_rad=.002)

# Lab skip detection and wrist geometry. Cartesian completion uses SDK + rest.
LAB_TASK_START = replace(MA_START, home_tolerance_m=.003, home_tolerance_rad=math.radians(.5),
                         wrist_factor=LAB_REACH_FACTOR, wrist_angular_limit_rad_s=2.,
                         measured_j7_limit_rad_s=2., measured_j1_j6_limit_rad_s=.5)


LAB_REST_SAMPLES = 3
# The Lab startup limit applies to every sample, including the final one.
LAB_START_JOINT_RAD_S = .1
REST_TRANSIENT_RAD_S = .007
LAB_REST_WAIT_NS = 125_000_000


def rest_confirmed(samples):
    """Allow a single transient, never on the final sample."""
    return len(samples) == LAB_REST_SAMPLES and samples[-1] and samples.count(False) <= 1


def factors(limits):
    return tuple(min(LAB_REACH_FACTOR, f) for f in limits.dynamics.factors)


def home_orientation(limits):
    for task in TASKS:
        if limits.configuration_path == f"builtin://lab/{task}":
            return start_xyzw(task)
    return XYZW


def home_motion(sdk, limits):
    return sdk.CartesianMotion(
        sdk.Affine(translation=HOME, quaternion=home_orientation(limits)), sdk.ReferenceType.Absolute,
        relative_dynamics_factor=sdk.RelativeDynamicsFactor(*factors(limits)), return_when_finished=True)


def check_pose(sample, raw, limits, pose_limits: HomePoseLimits, *, joint=False, lab_stream=False):
    frame = finite_vector(raw.F_T_EE, 16, "F_T_EE")
    if any(abs(a - b) > 1e-5 for a, b in zip(frame, MA_F_T_EE)):
        raise RuntimeError("F_T_EE differs from old MA tool frame")
    command, orientation = reference_pose(raw, joint=joint)
    if not limits.contains(command):
        raise RuntimeError("commanded EE outside Cartesian Home workspace")
    if not lab_stream and math.dist(sample.ee_position_base_m, command) > limits.tracking_error_limit_m:
        raise RuntimeError("Cartesian Home tracking error")
    if orientation_error(sample.ee_quaternion_base_xyzw, orientation) > ORIENTATION_TOLERANCE_RAD:
        raise RuntimeError("commanded and measured EE orientations disagree")
    twist = sample.estimated_cartesian_velocity_base
    if not lab_stream and twist and math.hypot(*twist.angular_rad_s) > pose_limits.max_angular_speed_rad_s:
        raise RuntimeError("Cartesian Home angular speed exceeded")
    return command, orientation


def needs_wrist(sample, command_xyzw, target):
    poses = (sample.ee_quaternion_base_xyzw, command_xyzw)
    return max(orientation_error(q, target) for q in poses) > math.radians(DIRECT_HOME_START_LIMIT_DEG) + 1e-12


# Panda (not FR3), https://frankarobotics.github.io/docs/robot_specifications.html
PANDA_MIN = (-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973)
PANDA_MAX = (2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973)


@dataclass(frozen=True)
class WristTransfer:
    start: tuple
    end: tuple
    source_xyzw: tuple
    measured_start: tuple
    factor: float

    @classmethod
    def plan(cls, sample, raw, cmd, quat, target, route):
        # The MA flange frame reverses Z. Positive Base yaw decreases J7.
        if target not in tuple(map(start_xyzw, TASKS)):
            raise RuntimeError("unknown wrist target")
        # Project the commanded orientation onto Base Z. Check both poses
        # against that projection so J7 never has to correct roll or pitch.
        half_yaw = math.atan2(quat[2], quat[3])
        source = (0., 0., math.sin(half_yaw), math.cos(half_yaw))
        route = route.for_wrist_start()
        if not route.at_home(sample, cmd, quat, expected_xyzw=source):
            raise RuntimeError("wrist transfer requires a vertical tool at Home XYZ")
        # Quaternion signs are arbitrary. Only preview the shortest turn,
        # and reject it if the endpoint exceeds the J7 travel range.
        delta = math.remainder(2 * (half_yaw - math.atan2(target[2], target[3])), math.tau)
        q = finite_vector(raw.q_d, 7, "q_d")
        end = (*q[:6], q[6] + delta)
        for pos in (q, end):
            cls.check_bounds(pos)
        plan = cls(q, end, source, tuple(sample.joint_positions_rad), route.wrist_factor)
        plan.check_rest(sample, raw, cmd, quat, route)
        return plan

    @staticmethod
    def check_bounds(q):
        if not all(lo + .05 < x < hi - .05 for x, lo, hi in zip(q, PANDA_MIN, PANDA_MAX)):
            raise RuntimeError("task wrist route near Panda joint limits")

    def check_axes(self, sample, raw, route, *, resting=False):
        """Check motion on both sides of the servo, before Cartesian conversion."""
        actual = sample.joint_positions_rad
        desired = finite_vector(raw.q_d, 7, "q_d")
        dq = finite_vector(raw.dq_d, 7, "dq_d")
        if resting and stationary_issue(dq):
            raise RuntimeError("wrist planner still moving")
        measured_j7 = sample.joint_velocities_rad_s[6]
        limit = route.max_angular_speed_rad_s if resting else route.wrist_angular_limit_rad_s
        measured_limit = limit if resting else route.measured_j7_limit_rad_s
        if abs(dq[6]) > limit or abs(measured_j7) > measured_limit:
            # Preserve the triggering sample. The caller handles stopping before logging.
            raise RuntimeError(
                f"task wrist velocity exceeded: robot_time_ms={sample.robot_time_ms} "
                f"measured_dq7={measured_j7!r} desired_dq7={dq[6]!r} desired_limit_rad_s={limit!r} measured_limit_rad_s={measured_limit!r} "
                f"measured_q7={actual[6]!r} desired_q7={desired[6]!r} "
                f"start_q7={self.start[6]!r} target_q7={self.end[6]!r}")
        for name, q, velocity in (("measured", actual, sample.joint_velocities_rad_s),
                                  ("desired", desired, dq)):
            self.check_bounds(q)
            speed_limit = (route.measured_j1_j6_limit_rad_s
                           if name == "measured" and not resting else STATIONARY_JOINT_RAD_S)
            for i in range(6):
                drift = q[i] - self.start[i]
                baseline = self.measured_start if name == "measured" else self.start
                if (abs(drift) > .005 or abs(q[i] - baseline[i]) > .005
                        or abs(velocity[i]) > speed_limit):
                    raise RuntimeError(f"outside task wrist joint corridor: {name} J{i+1} "
                                       f"delta={q[i]-baseline[i]:.7f} rad velocity={velocity[i]:.7f} rad/s")
            if not min(self.start[6], self.end[6]) - .005 <= q[6] <= max(self.start[6], self.end[6]) + .005:
                raise RuntimeError(f"outside task wrist joint corridor: {name} J7")
        if max(abs(a - b) for a, b in zip(actual, desired)) > .005:
            raise RuntimeError("task wrist tracking error")
        return desired

    def check_rest(self, sample, raw, cmd, quat, route):
        desired = self.check_axes(sample, raw, route, resting=True)
        self.check_path(sample, desired, cmd, quat, route, endpoint=True)

    def check_path(self, sample, desired, cmd, quat, route, *, endpoint=False):
        # Pair each EE pose with its own J7. check_axes bounds servo tracking error.
        for side, q, pos, ori in (
                ("measured", sample.joint_positions_rad, sample.ee_position_base_m, sample.ee_quaternion_base_xyzw),
                ("desired", desired, cmd, quat)):
            yaw = math.atan2(self.source_xyzw[2], self.source_xyzw[3]) + (self.start[6] - q[6]) / 2
            expected = (0., 0., math.sin(yaw), math.cos(yaw))
            if not route.matches_pose(pos, ori, expected, wrist_path=not endpoint):
                raise RuntimeError(f"wrist transfer left Home XYZ or expected yaw ({side})")

    @property
    def timeout(self):
        # Keep the supervision deadline independent of the planning factor.
        return 15 + abs(self.end[6] - self.start[6]) / .006

    def motion(self, sdk):
        import numpy as np
        self.check_bounds(self.start)
        self.check_bounds(self.end)
        if self.start[:6] != self.end[:6] or abs(self.end[6] - self.start[6]) > math.pi:
            raise RuntimeError("invalid single-axis wrist target")
        point = sdk.JointWaypoint(sdk.JointState(np.asarray(self.end).reshape(7, 1)),
                                  sdk.ReferenceType.Absolute)
        if (point.reference_type != sdk.ReferenceType.Absolute
                or not np.array_equal(point.target.position, self.end)
                or not np.array_equal(point.target.velocity, np.zeros(7))):
            raise RuntimeError("SDK wrist waypoint disagrees with preview")
        return sdk.JointWaypointMotion([point], relative_dynamics_factor=sdk.RelativeDynamicsFactor(
            self.factor, self.factor, self.factor), return_when_finished=True)


def run_home(sdk, robot, limits, route, emit, *, warnings=None, startup_confirm=None, monitor=None, trace=None,
             wrist_zero=False):
    if not limits.contains(HOME) or route.home_tolerance_m > limits.tracking_error_limit_m:
        raise ValueError("Home must fit inside the workspace and tracking limit")
    raw = None

    def read():
        nonlocal raw
        raw = robot.state
        if trace is not None:
            trace.observe(raw)
        return raw

    if trace is not None:
        output = emit

        def emit(event, **details):
            trace.event(event, **details)
            output(event, **details)

    reader = FrankyReadOnlyBackend(read)
    # Apply the wrist limit only during motion, never in the stop or handoff checks.
    wrist_route = replace(route, max_angular_speed_rad_s=route.wrist_angular_limit_rad_s)

    def snapshot(previous=None, active=False, transfer=None):
        if monitor is not None:
            monitor()
        sample = reader.read_state()
        check_sample_timing(sample, previous, limits)
        if transfer is not None:
            desired = transfer.check_axes(sample, raw, route)
        check_motion_safety(sample, raw, limits, active=active, joint=transfer is not None)
        if warnings is not None:
            warnings.speed(sample, limits.measured_ee_speed_warning_m_s)
        pose_route = wrist_route if transfer is not None and active else route
        command, orientation = check_pose(sample, raw, limits, pose_route, joint=transfer is not None)
        if transfer is not None:
            transfer.check_path(sample, desired, command, orientation, route)
        if not active and not planner_at_rest(raw, sample):
            raise RuntimeError("Cartesian planner is not at rest")
        return sample, command, orientation

    lab_start = startup_confirm is not None and not wrist_zero
    peak_limit = LAB_START_JOINT_RAD_S if lab_start else REST_TRANSIENT_RAD_S
    rest = deque(maxlen=LAB_REST_SAMPLES)

    def await_rest(previous=None):
        deadline = time.monotonic_ns() + LAB_REST_WAIT_NS
        while True:
            if previous is not None:
                time.sleep(POLL_S)
            sample, command, orientation = snapshot(previous)
            peak = stationary_issue(sample.joint_velocities_rad_s, limit=peak_limit)
            if peak:
                raise RuntimeError(f"robot is not stationary: {peak}")
            rest.append(lab_start or stationary_issue(sample.joint_velocities_rad_s) is None)
            if time.monotonic_ns() >= deadline:
                raise RuntimeError("robot is not stationary: insufficient stable samples within 125 ms")
            if rest_confirmed(rest):
                return sample, command, orientation
            previous = sample

    if wrist_zero and (startup_confirm is None or monitor is None):
        raise RuntimeError("wrist zero requires supervised startup")
    target = XYZW if wrist_zero else home_orientation(limits)
    motion = None if wrist_zero else home_motion(sdk, limits)
    if not robot.poll_motion():
        raise RuntimeError("another motion is active")
    start, cmd, quat = await_rest()
    emit("start_state", ee_base_m=start.ee_position_base_m, measured_xyzw=start.ee_quaternion_base_xyzw,
         commanded_base_m=cmd, commanded_xyzw=quat, q_rad=start.joint_positions_rad,
         distance_m=math.dist(start.ee_position_base_m, HOME),
         rotation_deg=math.degrees(orientation_error(start.ee_quaternion_base_xyzw, target)))
    if route.at_home(start, cmd, quat, expected_xyzw=target):
        emit("already_home")
        return
    wrist = None
    if startup_confirm is not None:
        if monitor is None:
            raise RuntimeError("task startup requires gripper monitoring")
        if wrist_zero or needs_wrist(start, quat, target):
            wrist = WristTransfer.plan(start, raw, cmd, quat, target, route)
            motion = wrist.motion(sdk)
            emit("wrist_preview", start_q_rad=wrist.start, target_q_rad=wrist.end,
                 wrist_factor=wrist.factor, wrist_angular_limit_rad_s=route.wrist_angular_limit_rad_s,
                 wrist_path_tolerance_deg=route.wrist_path_tolerance_deg,
                 delta_j7_deg=math.degrees(wrist.end[6] - wrist.start[6]), timeout_s=wrist.timeout)
        if not startup_confirm("wrist" if wrist else "home"):
            raise RuntimeError("task Home cancelled")
        rest.clear()
    before, current, rotation = await_rest(start if startup_confirm is None else None)
    # Direct local return must not initiate a large wrist reorientation.
    # Allow roundoff from matrix-to-quaternion conversion at exactly 5 degrees.
    if wrist:
        # Validate the confirmed path without rebuilding it from noisy feedback.
        wrist.check_rest(before, raw, current, rotation, route.for_wrist_start())
        if max(abs(x-y) for x,y in zip(raw.q_d, wrist.start)) > 1e-5:
            raise RuntimeError("joint command changed during confirmation")
    elif needs_wrist(before, rotation, target):
        raise RuntimeError(f"direct Cartesian Home requires start orientation within "
                           f"{DIRECT_HOME_START_LIMIT_DEG} degrees of Home")
    # Home acceptance must not relax the stationary pre-submission checks.
    drift_limit = min(route.home_tolerance_rad, MA_START.home_tolerance_rad)
    if (math.dist(before.ee_position_base_m, start.ee_position_base_m) > limits.preview_tolerance
            or math.dist(current, cmd) > limits.preview_tolerance
            or orientation_error(before.ee_quaternion_base_xyzw, start.ee_quaternion_base_xyzw) > drift_limit
            or orientation_error(rotation, quat) > drift_limit
            or max(abs(a-b) for a, b in zip(before.joint_positions_rad, start.joint_positions_rad)) > drift_limit):
        raise RuntimeError("robot moved during start checks")
    if not robot.poll_motion():
        raise RuntimeError("motion active before submission")
    check_sample_timing(before, None, limits)
    if route.at_home(before, current, rotation, expected_xyzw=target):
        emit("already_home")
        return

    if monitor is not None:
        monitor()
    deadline = time.monotonic() + (wrist.timeout if wrist else limits.timeout)
    progress_time = time.monotonic()
    progress = 0.
    previous, joined, settled = before, False, 0
    try:
        if wrist and trace is not None:
            trace.phase = "motion"
            trace.append("submission_attempt")
        robot.move(motion, asynchronous=True)
        while settled < 2:
            time.sleep(POLL_S)
            sample, command, orientation = snapshot(previous, active=True, transfer=wrist)
            previous = sample
            if wrist:
                moved = abs(sample.joint_positions_rad[6] - wrist.start[6])
                if moved > progress + .001:
                    progress, progress_time = moved, time.monotonic()
                elif time.monotonic() - progress_time > 3:
                    raise RuntimeError("task wrist transfer stalled")
            if time.monotonic() >= deadline:
                raise RuntimeError("Cartesian Home timeout")
            if not joined:
                joined = robot.poll_motion()
                continue
            if (sample.robot_mode != "Idle" or stationary_issue(sample.joint_velocities_rad_s)
                    or (wrist and not wrist_twist_quiet(sample)) or not planner_at_rest(raw, sample)):
                settled = 0
                continue
            if wrist:
                # A completed joint trajectory must hand off a valid Cartesian reference.
                c, r = check_pose(sample, raw, limits, route)
                limits.check_tcp(c, r, "handoff")
                if not route.at_home(sample, c, r, expected_xyzw=target):
                    raise RuntimeError("Cartesian handoff disagrees with wrist endpoint")
                wrist.check_rest(sample, raw, command, orientation, route)
                if max(abs(x-y) for x,y in zip(raw.q_d, wrist.end)) > WRIST_JOINT_ENDPOINT_RAD:
                    raise RuntimeError("wrist endpoint mismatch")
            # Lab Cartesian moves finish on SDK completion and confirmed rest.
            # Wrist handoff above and independent maintenance retain geometry checks.
            if not lab_start and not route.at_home(sample, command, orientation, expected_xyzw=target):
                raise RuntimeError(
                    "Cartesian Home endpoint mismatch: "
                    f"measured {1000*math.dist(sample.ee_position_base_m, HOME):.3f} mm, "
                    f"{orientation_error(sample.ee_quaternion_base_xyzw, target):.7f} rad, "
                    f"commanded {1000*math.dist(command, HOME):.3f} mm, "
                    f"{orientation_error(orientation, target):.7f} rad")
            settled += 1
    except BaseException as exc:
        try:
            if wrist and trace is not None:
                trace.append("motion_aborted", error_type=type(exc).__name__)
                trace.phase = "stop"

            def verify_joint(sample):
                check_motion_safety(sample, raw, limits, active=True, joint=True)
                pos, ori = check_pose(sample, raw, limits, route, joint=True)
                # A stop can be mid-path. Retain the strict rest velocity checks.
                desired = wrist.check_axes(sample, raw, route, resting=True)
                wrist.check_path(sample, desired, pos, ori, route)

            confirm_home_stop(sdk, robot, reader, limits, joined, emit, joint=wrist is not None,
                              verify_joint=verify_joint if wrist else None)
        except BaseException as stop_error:
            raise RuntimeError(f"STOP UNCONFIRMED: follow site stop procedure ({stop_error}); "
                               f"original error: {exc!r}") from stop_error
        raise
    emit("completed", ee_base_m=sample.ee_position_base_m, measured_xyzw=sample.ee_quaternion_base_xyzw,
         position_error_m=math.dist(sample.ee_position_base_m, HOME),
         orientation_error_rad=orientation_error(sample.ee_quaternion_base_xyzw, target))


class HomeTrace:
    """Bounded wrist trace. Only save to disk after supervision ends."""

    def __init__(self, task, route, capacity=30000):
        # More than 540 seconds at 50 Hz. Retain the latest samples on overflow.
        self.task = task
        self.limit = route.measured_j7_limit_rad_s
        self.j1_j6_limit = route.measured_j1_j6_limit_rad_s
        self.desired_limit = route.wrist_angular_limit_rad_s
        self.wrist_factor = route.wrist_factor
        self.rows = deque(maxlen=capacity)
        self.dropped = 0
        self.phase = "precheck"
        self.preview = None

    def append(self, event, **fields):
        # A diagnostic failure must not interrupt the fault-to-stop path.
        try:
            if len(self.rows) == self.rows.maxlen:
                self.dropped += 1
            self.rows.append(dict(event=event, phase=self.phase, host_monotonic_ns=time.monotonic_ns(), **fields))
        except Exception:
            self.dropped += 1

    def observe(self, raw):
        try:
            joints = {}
            for name in ("q", "q_d", "dq", "dq_d"):
                values = tuple(map(float, getattr(raw, name)))
                if len(values) != 7 or not all(map(math.isfinite, values)):
                    raise ValueError(name)
                joints[name] = values
            self.append("sample", robot_time_ms=int(raw.time.to_msec()),
                        robot_mode=raw.robot_mode.name, **joints)
        except Exception as exc:
            # Leave validation and stopping to the existing supervisor.
            self.append("sample_unavailable", error=type(exc).__name__)

    def event(self, name, **details):
        if name == "wrist_preview":
            self.preview = details
        self.append(name, **details)

    def save(self, directory, error=None):
        if self.preview is None:
            return None
        directory.mkdir(parents=True, exist_ok=True)
        path = directory / f"wrist_{self.task}_{time.time_ns()}.jsonl"
        moving = [r for r in self.rows if r["event"] == "sample" and r["phase"] == "motion"]
        summary = dict(task=self.task, path=str(path), dropped=self.dropped,
                       unavailable=sum(r["event"] == "sample_unavailable" for r in self.rows),
                       wrist_factor=self.wrist_factor, measured_j1_j6_limit_rad_s=self.j1_j6_limit,
                       motion_samples=len(moving), limit_rad_s=self.limit, desired_limit_rad_s=self.desired_limit,
                       stop_confirmed=any(r["event"] == "stop_confirmed" for r in self.rows),
                       completed=any(r["event"] == "completed" for r in self.rows),
                       error=str(error) if error is not None else None)
        trip = next((r for r in moving if abs(r["dq"][6]) > self.limit
                     or abs(r["dq_d"][6]) > self.desired_limit), None)
        summary["first_j7_exceedance"] = None if trip is None else dict(
            robot_time_ms=trip["robot_time_ms"], measured_rad_s=trip["dq"][6], desired_rad_s=trip["dq_d"][6])
        summary["max_motion_interval_ms"] = max(
            (b["robot_time_ms"] - a["robot_time_ms"] for a, b in zip(moving, moving[1:])), default=None)
        for key in ("dq", "dq_d"):
            summary["peak_abs_" + key + "7_rad_s"] = max((abs(r[key][6]) for r in moving), default=None)
        with path.open("x", encoding="utf-8") as stream:
            for row in self.rows:
                stream.write(json.dumps(row, allow_nan=False) + "\n")
            stream.write(json.dumps(dict(event="summary", **summary), allow_nan=False) + "\n")
        return summary
