"""Plan locally approved episode resets and require whole-route validation for dynamic paths."""

import hashlib
import json
import math
import os
import subprocess
import time
import uuid
from contextlib import suppress
from dataclasses import asdict, dataclass, replace
from pathlib import Path
from typing import Optional, Tuple

from . import controller_ipc as ipc
from .gripper import ROBOTIQ_MOVE_TIMEOUT_S, gripper_fresh
from .control_protocol import COMMAND_TTL_NS, RobotCommand, encode, Quaternion, XYZ, finite_number, finite_vector, unit_quaternion
from .franky_motion import (
    Limits, STOP_WAIT_S, check_motion_safety, commanded_pose, landing_tolerance_m, planner_at_rest, planner_start, stationary_issue,
    MIN_OBSERVED_M, ORIENTATION_TOLERANCE_RAD, POLL_S, check_translation, orientation_error, translation_budget_m,
)


VALIDATOR_TIMEOUT_S = 10.0
RESET_ORIENTATION_TOLERANCE_RAD = 1e-4


@dataclass(frozen=True)
class Bounds:
    low: tuple
    high: tuple

    @classmethod
    def load(cls, data, size, name):
        low = finite_vector(data["min"], size, f"{name} minimum")
        high = finite_vector(data["max"], size, f"{name} maximum")
        if any(a > b for a, b in zip(low, high)):
            raise ValueError(f"{name} has reversed bounds")
        return cls(low, high)

    def contains(self, point):
        return all(a <= value <= b for a, value, b in zip(self.low, point, self.high))


@dataclass(frozen=True)
class ResetWorkspace:
    bounds: Bounds
    review: str

    @classmethod
    def load(cls, data):
        if not isinstance(data, dict) or set(data) != {"min", "max", "review"}:
            raise ValueError("reset_workspace_base_m requires min, max and review")
        review = data["review"]
        if not isinstance(review, str) or not review.strip():
            raise ValueError("reset workspace requires a site review reference")
        bounds = Bounds.load(data, 3, "reset workspace")
        if any(a >= b for a, b in zip(bounds.low, bounds.high)):
            raise ValueError("reset workspace must have positive extent on every axis")
        return cls(bounds, review.strip())

    def apply(self, limits):
        return replace(limits, workspace_min=self.bounds.low, workspace_max=self.bounds.high)


@dataclass(frozen=True)
class ResetState:
    measured_ee_base_m: XYZ
    commanded_ee_base_m: XYZ
    measured_ee_quaternion_xyzw: Quaternion
    commanded_ee_quaternion_xyzw: Quaternion
    measured_joint_positions_rad: tuple
    gripper_position: int
    timestamp_ns: int


@dataclass(frozen=True)
class RouteWindow:
    ee: Bounds
    joints: Bounds

    def check(self, state):
        if not (self.ee.contains(state.measured_ee_base_m)
                and self.ee.contains(state.commanded_ee_base_m)
                and self.joints.contains(state.measured_joint_positions_rad)):
            raise ValueError("robot state is outside the validated reset route window")


@dataclass(frozen=True)
class DynamicReset:
    start: Bounds
    clearance: Bounds
    clearance_z: float
    validator: Path

    @classmethod
    def load(cls, data, config, home, limits):
        start = Bounds.load(data["start_region_base_m"], 3, "reset start region")
        clearance = Bounds.load(data["clearance_region_base_m"], 3, "reset clearance region")
        z = finite_number(data["clearance_z_base_m"], "reset clearance Z")
        if not all(limits.contains(point) for point in (start.low, start.high, clearance.low, clearance.high, home)):
            raise ValueError("dynamic reset regions and home must lie inside the approved workspace")
        if (z < max(start.high[2], home[2])
                or not all(clearance.contains((*point[:2], z)) for point in (start.low, start.high, home))):
            raise ValueError("reset clearance plane must cover the start region and home from above")
        program = data["validator_executable"]
        if not isinstance(program, str) or not program:
            raise ValueError("dynamic reset requires a local route validator executable")
        validator = (config.parent / program).resolve()
        if not validator.is_file() or not os.access(validator, os.X_OK):
            raise ValueError("dynamic reset route validator is not executable")
        return cls(start, clearance, z, validator)

    def check_start(self, state):
        if not all(self.start.contains(point) for point in (state.measured_ee_base_m, state.commanded_ee_base_m)):
            raise ValueError("measured or commanded EE is outside the approved reset start region")

    def targets(self, state, home, limits):
        self.check_start(state)
        actual, origin = state.measured_ee_base_m, state.commanded_ee_base_m
        gap = math.dist(actual, origin)
        budget = translation_budget_m(limits)
        if gap >= budget:
            raise ValueError("initial EE gap leaves no Cartesian reset step budget")
        # Reserve half each budget for tracking and numerical margin. The live
        # guard still applies the full existing gap-plus-translation check.
        targets = []
        for end in ((*origin[:2], self.clearance_z), (*home[:2], self.clearance_z), home):
            distance = math.dist(origin, end)
            if not targets and gap and distance:
                first_step = (budget - gap) / 2
                if distance > first_step:
                    if first_step < MIN_OBSERVED_M:
                        raise ValueError("initial EE gap leaves no usable Cartesian reset step")
                    origin = tuple(a + (b - a) * first_step / distance for a, b in zip(origin, end))
                    targets.append(origin)
            count = math.ceil(math.dist(origin, end) / limits.reset_segment_limit_m)
            for index in range(1, count):
                targets.append(tuple(a + (b - a) * index / count for a, b in zip(origin, end)))
            if count:
                targets.append(end)
            origin = end
        return tuple(targets)


def checked_segments(measured, commanded, targets, limits):
    segments = []
    for index, target in enumerate(targets, 1):
        try:
            check_translation(measured, commanded, target, limits, allow_zero=True)
        except ValueError as exc:
            raise ValueError(f"reset segment {index}: {exc}") from exc
        segments.append({"from_measured_base_m": measured, "from_commanded_base_m": commanded,
                         "target_ee_position_base_m": target, "commanded_distance_m": math.dist(commanded, target)})
        measured = commanded = target
    return segments


def validate_route(program, request, monitor):
    """Ask the site's read-only validator, continuing to poll for a local stop."""
    payload = json.dumps(request, allow_nan=False, sort_keys=True).encode("utf-8")
    digest = hashlib.sha256(payload).hexdigest()
    monitor()
    try:
        with subprocess.Popen([str(program)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              stderr=subprocess.DEVNULL) as process:
            deadline = time.monotonic() + VALIDATOR_TIMEOUT_S
            try:
                while True:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise RuntimeError("dynamic reset route validator timed out")
                    try:
                        output, _ = process.communicate(payload, timeout=min(POLL_S, remaining))
                    except subprocess.TimeoutExpired:
                        payload = None
                        monitor()
                    else:
                        break
                monitor()
            finally:
                if process.poll() is None:
                    process.kill()
            if process.returncode != 0:
                raise RuntimeError("dynamic reset route validator failed")
    except OSError as exc:
        raise RuntimeError("dynamic reset route validator is unavailable") from exc
    try:
        result = json.loads(output)
        if (result["request_sha256"] != digest or result["valid"] is not True
                or result["joint_feasible"] is not True or result["tool_clear"] is not True
                or result["collision_free"] is not True):
            raise ValueError("validator did not certify the complete route")

        def windows(key, count):
            entries = result[key]
            if not isinstance(entries, list) or len(entries) != count:
                raise ValueError(f"validator did not provide all {key}")
            return tuple(RouteWindow(Bounds.load(entry["ee_base_m"], 3, "validator EE window"),
                                     Bounds.load(entry["joint_rad"], 7, "validator joint window"))
                         for entry in entries)

        leg_count = len(request["segments"])
        return windows("state_windows", leg_count + 1), windows("motion_windows", leg_count)
    except (ValueError, KeyError, TypeError) as exc:
        raise ValueError(f"dynamic reset route not validated: {exc}") from exc


@dataclass(frozen=True)
class ResetPlan:
    config_sha256: str
    entry: Optional[XYZ]
    entry_tolerance_m: Optional[float]
    targets: Tuple[XYZ, ...]
    orientation: Quaternion
    gripper: Tuple[int, int, int]
    dynamic: Optional[DynamicReset] = None
    landing_tolerance_m: Optional[float] = None
    workspace: Optional[ResetWorkspace] = None

    def limits_for_reset(self, limits):
        return self.workspace.apply(limits) if self.workspace else limits

    @classmethod
    def load(cls, path, limits):
        source = path.read_bytes()
        data = json.loads(source)
        if not isinstance(data, dict):
            raise ValueError("reset configuration must be a JSON object")
        mode = data.get("mode", "fixed")
        if mode not in ("fixed", "dynamic"):
            raise ValueError("reset mode must be fixed or dynamic")
        workspace = None
        if "reset_workspace_base_m" in data:
            workspace = ResetWorkspace.load(data["reset_workspace_base_m"])
        landing_tolerance = None
        if "landing_tolerance_m" in data:
            landing_tolerance = finite_number(data["landing_tolerance_m"], "landing_tolerance_m")
            if landing_tolerance <= 0:
                raise ValueError("landing_tolerance_m must be positive")
        initial = finite_vector(data["initial_ee_position_base_m"], 3, "reset initial EE position")
        orientation = unit_quaternion(data["ee_quaternion_base_xyzw"], "reset EE orientation")
        grip = data["gripper"]
        values = tuple(grip[key] for key in ("position", "speed", "force"))
        if any(type(value) is not int or not 0 <= value <= 255 for value in values):
            raise ValueError("reset Robotiq position, speed, and force must be register bytes")
        digest = hashlib.sha256(source).hexdigest()
        if mode == "dynamic":
            dynamic = DynamicReset.load(data, path, initial, workspace.apply(limits) if workspace else limits)
            return cls(digest, None, None, (initial,), orientation, values, dynamic,
                       landing_tolerance_m=landing_tolerance, workspace=workspace)
        entry = finite_vector(data["entry_ee_position_base_m"], 3, "reset entry EE position")
        tolerance = finite_number(data["entry_tolerance_m"], "reset entry tolerance")
        if not 0 < tolerance <= limits.reset_entry_limit_m:
            raise ValueError("reset entry tolerance must be positive and within the approved step limit")
        waypoints = data["return_waypoints_base_m"]
        if not isinstance(waypoints, list):
            raise ValueError("reset return waypoints must be a list of Robot Base XYZ positions")
        targets = tuple(finite_vector(point, 3, "reset waypoint") for point in waypoints) + (initial,)
        plan = cls(digest, entry, tolerance, targets, orientation, values,
                   landing_tolerance_m=landing_tolerance, workspace=workspace)
        plan.validate(entry, entry, orientation, limits)
        return plan

    def validate(self, measured, commanded, orientation, limits):
        if self.dynamic is not None:
            raise ValueError("dynamic reset requires live measured and commanded robot state")
        if max(math.dist(measured, self.entry), math.dist(commanded, self.entry)) > self.entry_tolerance_m:
            raise ValueError("current EE is outside the approved reset entry tolerance")
        if orientation_error(orientation, self.orientation) > RESET_ORIENTATION_TOLERANCE_RAD:
            raise ValueError("commanded EE orientation differs from the approved reset orientation")
        return checked_segments(measured, commanded, self.targets, self.limits_for_reset(limits))

    def prepare_dynamic(self, state, limits, monitor):
        if orientation_error(state.commanded_ee_quaternion_xyzw, self.orientation) > RESET_ORIENTATION_TOLERANCE_RAD:
            raise ValueError("commanded EE orientation differs from the approved reset orientation")
        limits = self.limits_for_reset(limits)
        targets = self.dynamic.targets(state, self.targets[-1], limits)
        segments = checked_segments(state.measured_ee_base_m, state.commanded_ee_base_m, targets, limits)
        request = {
            "version": 1, "frame": "robot_base", "config_sha256": self.config_sha256,
            "start": asdict(state), "segments": segments, "held_ee_quaternion_base_xyzw": self.orientation,
            "home_ee_position_base_m": self.targets[-1], "gripper_after_return": self.gripper_settings,
            "start_region_base_m": asdict(self.dynamic.start),
            "clearance_region_base_m": asdict(self.dynamic.clearance), "clearance_z_base_m": self.dynamic.clearance_z,
            "limits": limits.validator_limits(), "orientation_tolerance_rad": ORIENTATION_TOLERANCE_RAD,
            "commanded_orientation_tolerance_rad": RESET_ORIENTATION_TOLERANCE_RAD,
        }
        windows, motion_windows = validate_route(self.dynamic.validator, request, monitor)
        windows[0].check(state)
        if motion_windows:
            motion_windows[0].check(state)
        for index, target in enumerate(targets):
            motion = motion_windows[index].ee
            if (not motion.contains(segments[index]["from_commanded_base_m"])
                    or not motion.contains(target) or not windows[index + 1].ee.contains(target)):
                raise ValueError("validated reset route windows do not cover their waypoint")
            if segments[index]["from_commanded_base_m"][:2] != target[:2] and not all(
                    self.dynamic.clearance.contains(point) for point in (motion.low, motion.high)):
                raise ValueError("validated traverse leaves the approved clearance region")
        if not windows[-1].ee.contains(self.targets[-1]):
            raise ValueError("validated reset route window does not cover home")
        return targets, segments, windows, motion_windows

    @property
    def gripper_settings(self):
        return dict(zip(("rPR", "rSP", "rFR"), self.gripper))

    def preview(self, measured, commanded, orientation, limits):
        return self.preview_segments(self.validate(measured, commanded, orientation, limits), orientation)

    def preview_segments(self, segments, orientation):
        result = {"execution_disabled": True, "frame": "robot_base", "config_sha256": self.config_sha256,
                  "held_ee_quaternion_base_xyzw": orientation, "segments": segments,
                  "gripper_after_return": self.gripper_settings}
        if self.workspace:
            result["reset_workspace_base_m"] = dict(min=self.workspace.bounds.low, max=self.workspace.bounds.high,
                                                    review=self.workspace.review)
        return result


def reset_state(controller, commanded, orientation):
    sample = controller.sample
    with controller.gripper_lock:
        gripper = controller.gripper_sample
    if not gripper_fresh(gripper, time.monotonic_ns()):
        raise RuntimeError("dynamic reset requires fresh Robotiq feedback")
    return ResetState(sample.ee_position_base_m, commanded, sample.ee_quaternion_base_xyzw, orientation,
                      sample.joint_positions_rad, gripper["registers"]["gPO"], sample.host_observed_unix_ns)


def read_reset_state(controller, interrupted, publish_state):
    time.sleep(POLL_S)
    if interrupted():
        raise RuntimeError("episode reset interrupted")
    controller.read()
    publish_state(controller.state())
    if controller.sample is None or controller.fault_reason is not None:
        raise RuntimeError(controller.fault_reason or "no fresh robot measurement during reset")


def settled_reset_pose(controller, plan):
    sample = controller.sample
    check_motion_safety(sample, controller.raw, controller.limits, active=True)
    commanded, orientation = planner_start(controller.raw, sample, require_rest=False)
    if orientation_error(orientation, plan.orientation) > RESET_ORIENTATION_TOLERANCE_RAD:
        raise RuntimeError("commanded EE orientation differs from the approved reset orientation")
    if (controller.measurement.cartesian_velocity_base is None or sample.robot_mode != "Idle"
            or stationary_issue(sample.joint_velocities_rad_s) is not None
            or not planner_at_rest(controller.raw, sample)):
        return None
    return commanded, orientation


def wait_for_reset_settling(controller, plan, read, deadline_ns, ready):
    settled = False
    while time.monotonic_ns() < deadline_ns:
        read()
        pose = settled_reset_pose(controller, plan)
        if ready() and pose is not None:
            if settled and time.monotonic_ns() < deadline_ns:
                return pose
            settled = True
        else:
            settled = False
    raise RuntimeError("episode reset settling exceeded the motion deadline")


def execute_episode_reset(controller, plan, interrupted, publish_state, gripper_idle, restore_gripper, prepared=None):
    """Run each return waypoint with the existing one-shot supervision."""
    def read_stopped():
        read_reset_state(controller, interrupted, publish_state)

    def stationary():
        read_stopped()
        pose = settled_reset_pose(controller, plan)
        if pose is None:
            raise RuntimeError("robot moved during reset validation or gripper restore")
        return pose

    task_limits = controller.limits
    try:
        controller.limits = plan.limits_for_reset(task_limits)
        controller.resetting = True
        controller.sample = None  # Start a new velocity estimate after stopping the policy.
        deadline = time.monotonic_ns() + int(STOP_WAIT_S * 1e9)
        commanded, orientation = wait_for_reset_settling(controller, plan, read_stopped, deadline, gripper_idle)
        dynamic = plan.dynamic is not None
        targets = plan.targets
        home = targets[-1]
        home_tolerance = plan.landing_tolerance_m or landing_tolerance_m(0.0)
        if dynamic:
            start = reset_state(controller, commanded, orientation)

            def monitor_validation():
                stationary()
                if not gripper_idle():
                    raise RuntimeError("Robotiq became active during reset validation")

            if prepared is None:
                targets, _, windows, motion_windows = plan.prepare_dynamic(start, controller.limits, monitor_validation)
                commanded, orientation = stationary()
            else:
                start, (targets, _, windows, motion_windows) = prepared
            plan.dynamic.check_start(reset_state(controller, commanded, orientation))
        else:
            plan.validate(controller.sample.ee_position_base_m, commanded, orientation, controller.limits)

        def verify_window(window, commanded, orientation, *, check_gripper=True):
            state = reset_state(controller, commanded, orientation)
            window.check(state)
            if check_gripper and state.gripper_position != start.gripper_position:
                raise RuntimeError("Robotiq position changed during the validated return")

        # The local reset grant owns the controller until all segments have settled.
        controller.status = "disarmed"
        for index, target in enumerate(targets):
            actual = controller.sample.ee_position_base_m
            distance = math.dist(actual, target)
            tolerance = plan.landing_tolerance_m or landing_tolerance_m(distance)
            if index == len(targets) - 1:
                home_tolerance = tolerance
            if not gripper_idle():
                raise RuntimeError("Robotiq became active during reset")
            if dynamic:
                verify_window(windows[index], commanded, orientation)
                verify_window(motion_windows[index], commanded, orientation)
            if max(distance, math.dist(commanded, target)) < MIN_OBSERVED_M:
                check_translation(actual, commanded, target, controller.limits, allow_zero=True)
                continue
            issue = controller.arm()
            if issue is not None:
                raise RuntimeError(issue)
            command = RobotCommand(controller.session_id, controller.sequence, time.time_ns(), COMMAND_TTL_NS,
                                   target, plan.orientation)
            receipt = controller.submit(encode(command), interrupted)
            if not receipt.accepted:
                raise RuntimeError(receipt.reason)

            def check_pending_waypoint():
                if not gripper_idle():
                    raise RuntimeError("Robotiq became active during reset waypoint")
                if dynamic:
                    verify_window(motion_windows[index], *commanded_pose(controller.raw))
                return True

            while controller.status == "moving":
                read_stopped()
                check_pending_waypoint()
                controller.supervise(reset_waypoint=index + 1, reset_landing_tolerance_m=tolerance)
            if controller.status != "disarmed":
                raise RuntimeError(controller.fault_reason or "reset waypoint did not complete")
            commanded, orientation = wait_for_reset_settling(
                controller, plan, read_stopped, controller.deadline_ns, check_pending_waypoint,
            )

        def monitor_gripper_restore(submitted):
            commanded, orientation = stationary()
            if dynamic:
                verify_window(windows[-1], commanded, orientation, check_gripper=not submitted)
            # Fresh feedback must remain within the same accepted home region.
            if math.dist(controller.sample.ee_position_base_m, home) > home_tolerance:
                raise RuntimeError("EE drifted from the reset endpoint")

        return restore_gripper(monitor_gripper_restore)
    except BaseException:
        if controller.status in ("armed", "moving"):
            controller.stop(None if interrupted() else "episode_reset_failed")
        if controller.status != "fault":
            controller.status = "stopped"
        raise
    finally:
        controller.limits = task_limits
        controller.resetting = False


class ResetRequests:
    """Keep one preview and one single-use reset authorization on the controller thread."""

    def __init__(self, plan, controller, stop, interrupted, reply):
        self.plan = plan
        self.digest = plan.config_sha256.encode("ascii")
        self.controller = controller
        self.stop = stop
        self.interrupted = interrupted
        self.reply = reply
        self.preview = self.prepared = self.pending = None
        self.last_stamp = 0

    def queue_preview(self, address, digest):
        if digest == b"interactive":
            self.stop.set()
        self.preview = address, digest

    def show_preview(self, active, read, gripper_idle):
        address, digest = self.preview
        self.preview = None
        interactive = digest == b"interactive"
        controller = self.controller
        try:
            if not interactive and digest != self.digest:
                raise ValueError("reset preview configuration digest mismatch")
            if (controller.status not in ("disarmed", "stopped") or controller.fault_reason is not None
                    or active or self.interrupted()):
                raise ValueError("reset preview requires an idle controller with no active policy authorization")
            result, prepared = prepare_reset_preview(
                controller, self.plan, interactive, lambda: read(interactive), gripper_idle,
            )
            if interactive:
                token = uuid.uuid4().hex
                self.prepared = address, token.encode("ascii"), prepared
                result.update(confirmation_token=token, waypoint_timeout_s=controller.limits.timeout)
        except (ValueError, RuntimeError) as exc:
            result = {"error": str(exc)}
        self.reply(address, result)

    def confirm(self, address, stamp, token):
        if (self.prepared is None or self.prepared[:2] != (address, token)
                or self.controller.status != "stopped" or self.controller.fault_reason is not None
                or self.interrupted() or self.pending is not None or stamp <= self.last_stamp):
            self.reply(address, {"error": "reset preview is no longer available"})
            return
        self.pending = address, self.prepared[2]
        self.prepared = None
        self.last_stamp = stamp

    def request(self, stamp):
        if stamp > self.last_stamp:
            self.last_stamp = stamp
            if self.pending is None:
                self.pending = None, None  # Direct authorization has no reply address or preview.

    def take(self):
        request = self.pending
        if request is not None:
            self.pending = self.prepared = None
        return request

    def cancel(self):
        # Keep the queued preview for processing after the stop, but revoke all authorizations.
        if self.pending is not None and self.pending[0]:
            self.reply(self.pending[0], {"error": "episode reset interrupted"})
        self.pending = self.prepared = None


def prepare_reset_preview(controller, reset_plan, interactive, read, reset_gripper_idle):
    task_limits = controller.limits
    try:
        controller.limits = reset_plan.limits_for_reset(task_limits)
        return _preview_route(controller, reset_plan, interactive, read, reset_gripper_idle)
    finally:
        controller.limits = task_limits


def _preview_route(controller, reset_plan, interactive, read, reset_gripper_idle):
    if interactive:
        deadline = time.monotonic_ns() + int(STOP_WAIT_S * 1e9)
        commanded, orientation = wait_for_reset_settling(controller, reset_plan, read, deadline, reset_gripper_idle)
    else:
        issue = controller._admission_issue()
        if issue is None:
            issue = stationary_issue(controller.sample.joint_velocities_rad_s)
        if issue is not None:
            raise ValueError(issue)
        commanded, orientation = planner_start(controller.raw, controller.sample)
    if reset_plan.dynamic is None:
        result = reset_plan.preview(controller.sample.ee_position_base_m, commanded, orientation, controller.limits)
        if interactive:
            result.update(mode="fixed", route_validated=False)
        return result, None
    if not reset_gripper_idle():
        raise ValueError("dynamic reset preview requires a stationary Robotiq")
    snapshot = reset_state(controller, commanded, orientation)

    def monitor():
        read()
        if settled_reset_pose(controller, reset_plan) is None or not reset_gripper_idle():
            raise RuntimeError("robot moved during reset preview")

    route = reset_plan.prepare_dynamic(snapshot, controller.limits, monitor)
    _, segments, _, _ = route
    result = reset_plan.preview_segments(segments, reset_plan.orientation)
    result.update(mode="dynamic", start=asdict(snapshot), route_validated=True)
    return result, (snapshot, route)


def interactive_reset():
    with ipc.reset_reply_channel() as channel:
        channel.settimeout(VALIDATOR_TIMEOUT_S + 2 * STOP_WAIT_S + 3)
        channel.send(b"preview-reset interactive")
        preview = ipc.read_reset_reply(channel)
        token = preview.pop("confirmation_token")
        print(json.dumps(preview, indent=2), flush=True)
        print("Dynamic route certified by the configured validator." if preview["route_validated"] else
              "Fixed route. Confirm it matches the locally reviewed physical route.", flush=True)
        try:
            answer = input("Type reset to authorize this route: ")
        except EOFError:
            answer = ""
        if answer.strip() != "reset":
            print("Reset cancelled. The policy is stopped.")
            return
        channel.settimeout(len(preview["segments"]) * preview["waypoint_timeout_s"]
                           + ROBOTIQ_MOVE_TIMEOUT_S + 2 * STOP_WAIT_S + 3)
        channel.send(f"confirm-reset {time.monotonic_ns()} {token}".encode("ascii"))
        try:
            print(json.dumps(ipc.read_reset_reply(channel), indent=2))
        except (KeyboardInterrupt, OSError):
            with suppress(OSError):
                channel.send(b"stop")
            raise


def reset_command(args, parser):
    """Legacy reset client. Lab task Home uses the independent Cartesian launcher."""
    overrides = (args.limits, args.start_ee_base_m, args.commanded_ee_base_m, args.ee_quaternion_base_xyzw)
    manual = any(value is not None for value in overrides)
    if args.interactive:
        if args.config is not None or manual:
            parser.error("interactive reset uses the controller's state, loaded route, and loaded limits")
        interactive_reset()
        return 0
    if args.config is None:
        parser.error("--config is required for reset --dry-run or --authorize")
    if not manual:
        if args.authorize:
            ipc.private_directory(ipc.XYZ_SOCKET.parent)
        digest = hashlib.sha256(args.config.read_bytes()).hexdigest()
        if args.authorize:
            ipc.send_command(f"reset {time.monotonic_ns()} {digest}".encode("ascii"))
            print("Local reset requested. Check the controller log and wait for disarmed state.")
            return 0
        with ipc.reset_reply_channel() as channel:
            channel.settimeout(VALIDATOR_TIMEOUT_S + 1)
            channel.send(f"preview-reset {digest}".encode("ascii"))
            result = ipc.read_reset_reply(channel)
    else:
        if args.authorize:
            parser.error("reset --authorize uses the live controller state and its loaded limits")
        if args.start_ee_base_m is None:
            parser.error("live reset preview uses the controller's state and loaded limits")
        if args.limits is None:
            parser.error("manual reset preview requires --limits")
        limits = Limits.load(args.limits)
        plan = ResetPlan.load(args.config, limits)
        start = finite_vector(args.start_ee_base_m, 3, "measured start")
        commanded = finite_vector(args.commanded_ee_base_m or start, 3, "commanded start")
        orientation = unit_quaternion(args.ee_quaternion_base_xyzw or plan.orientation, "commanded start quaternion")
        result = plan.preview(start, commanded, orientation, limits)
    print(json.dumps(result, indent=2))
    return 0
