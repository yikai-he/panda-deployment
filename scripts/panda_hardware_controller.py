#!/usr/bin/env python3
"""Franky ROS1 endpoint for local one-shot motion, telemetry and action previews."""

import argparse
import errno
import hashlib
import ipaddress
import json
import logging
import os
import socket
import sys
import tempfile
import threading
import time
import uuid
from collections import deque
from contextlib import contextmanager, suppress
from copy import deepcopy
from dataclasses import replace
from pathlib import Path
from urllib.parse import urlparse

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from panda_deployment.control_protocol import (
    ACTION_PREVIEW_RESULT_TOPIC, ACTION_PREVIEW_TOPIC, HARDWARE_RESULT_TOPIC, HARDWARE_STATE_TOPIC,
    PUSH_TASK, REACH_TASK, LAB_REACH_TASK,
    ActionPreview, RegistrationHold, MotionResult, RobotCommand, RobotMeasurement, RobotState, decode, encode,
    finite_vector, unit_quaternion,
)
from panda_deployment.lab_tasks import CONTROL, FIXED_POLICIES, DYNAMIC_POLICIES, LAB_POLICY_IDS, STREAM_POLICIES
from panda_deployment.cartesian_home import HOME
from panda_deployment.reach_warnings import EventLog
from panda_deployment.task_progress import TaskProgress
from panda_deployment.diagnostics import configuration_summary
from panda_deployment.franky_motion import (
    Limits, POLL_S, STOP_WAIT_S, check_motion_safety, check_reach_target, check_translation,
    open_robot, stationary_issue,
)
from panda_deployment.controller import (
    Controller, ExecutionMode, ARM_WINDOW_NS, COMMAND_TTL_NS, MEASURED_POLICIES, XYZ_HEARTBEAT_TIMEOUT_NS,
    execution_mode, load_lab_controller, preview_action, submit_xyz_action, validate_lab_start, within_ttl,
)
from panda_deployment.gripper import (
    RegistrationGrip, TargetEcho, ROBOTIQ_ACK_TIMEOUT_NS, ROBOTIQ_INPUT, ROBOTIQ_OUTPUT, ROBOTIQ_MAX_AGE_NS,
    ROBOTIQ_MOVE_TIMEOUT_S, ROBOTIQ_POSITION_TOLERANCE, SEND_WAIT_S,
    check_gripper_owner, check_gripper_topics, grip_outcome, gripper_feedback, gripper_fresh,
    gripper_move, gripper_problem, lab_closed, lab_open, load_gripper_profile, robotiq_ready, send_gripper, stop_robotiq,
)
from panda_deployment.episode_reset import (
    VALIDATOR_TIMEOUT_S, ResetPlan, execute_episode_reset, prepare_reset_preview, read_reset_state,
)
from panda_deployment.perception.transforms import transform_point
from panda_deployment.robot_state import private_directory


NAMESPACE = "/panda_hardware"
STATE = HARDWARE_STATE_TOPIC
COMMAND = NAMESPACE + "/command"
RECEIPT = NAMESPACE + "/receipt"
RESULT = HARDWARE_RESULT_TOPIC
ARM = NAMESPACE + "/arm"
STOP = NAMESPACE + "/stop"
MOTION_TEST_RSP = 255
MOTION_TEST_RFR = 5
XYZ_SOCKET = Path(os.environ.get("XDG_RUNTIME_DIR") or f"/run/user/{os.getuid()}") / "panda-action-xyz.sock"
TASK_HZ = 8.0
GRIPPER_PERIOD_NS = 125_000_000


def check_ros_transport(environ=None, *, networked=False):
    environ = os.environ if environ is None else environ
    master = urlparse(environ.get("ROS_MASTER_URI", ""))
    ros_ip = environ.get("ROS_IP", "")
    ipv4 = not environ.get("ROS_HOSTNAME") and environ.get("ROS_IPV6") != "on"
    if networked:
        if not (ipv4 and master.scheme == "http" and master.port and not master.username
                and master.path in ("", "/") and not master.query and not master.fragment):
            raise ValueError("networked ROS mode needs an HTTP IPv4 ROS Master and ROS_HOSTNAME unset")
        for value in (master.hostname, ros_ip):
            address = ipaddress.IPv4Address(value)
            if address.is_unspecified or address.is_multicast or address.is_reserved:
                raise ValueError("ROS Master and ROS_IP must be unicast IPv4 addresses")
    elif not (ipv4 and master.scheme == "http" and master.hostname == ros_ip == "127.0.0.1" and master.port):
        raise ValueError("use an isolated IPv4 loopback ROS master and ROS_IP=127.0.0.1 with ROS_HOSTNAME unset")


def check_names(ros):
    if any(ros.resolve_name(name) != name for name in (
            STATE, COMMAND, RECEIPT, RESULT, ARM, STOP, ACTION_PREVIEW_TOPIC, ACTION_PREVIEW_RESULT_TOPIC)):
        raise ValueError("hardware topics and services cannot be remapped")


def load_preview_adapter(path, *, state_only=False):
    import numpy as np
    import yaml

    from panda_deployment.action_adapter import ActionAdapter

    config = yaml.safe_load(path.read_text(encoding="utf-8"))
    if "lab_preview_task" in config:
        if not state_only:
            raise ValueError("Lab preview configuration requires state-only mode")
        return ActionAdapter.lab_task(config["lab_preview_task"],
                                       tcp_offset_ee_m=config.get("tcp_offset_ee_m"),
                                       pad_offsets_by_width_m=config.get("pad_offsets_by_width_m"))
    if config.get("task") in LAB_POLICY_IDS.values() and config["task"] != LAB_REACH_TASK:
        raise ValueError("Use lab_preview_task for a non-Reach Lab-v3 preview")
    if config.get("task") == LAB_REACH_TASK:
        from panda_deployment.policy import check_lab_reach_frames
        check_lab_reach_frames(config)
    state = config["robot_state"]
    if (state["source"] != "ros1" or state["frame"] != "robot_base" or state["tcp_reference"] != "ee_proxy"
            or state.get("topic", STATE) != STATE):
        raise ValueError("action preview requires the hardware ROS policy YAML with the existing EE-to-TCP offset")
    ee_from_tcp = np.eye(4)
    ee_from_tcp[:3, 3] = finite_vector(state.get("tcp_offset_ee_m"), 3, "robot_state.tcp_offset_ee_m")
    # The remote actor does not send its goal. Only label a local, optional reference.
    goal = config.get("goal")
    reference = None
    if config.get("task") in MEASURED_POLICIES and isinstance(goal, dict) and goal.get("frame") == "policy_world":
        try:
            reference = finite_vector(goal.get("position_m"), 3, "diagnostic goal")
        except (ValueError, TypeError, OverflowError):
            pass
    return ActionAdapter(config["calibration"]["T_policy_world_base"], ee_from_tcp=ee_from_tcp,
                         policy_task=config.get("task", PUSH_TASK), diagnostic_goal_world_m=reference)


def poll_xyz_access(channel, arm, stop, *, grant_after_ns=0, reset=None, reset_digest=None, preview_reset=None, confirm_reset=None):
    grant = None
    for _ in range(16):
        try:
            data, address = channel.recvfrom(128)
        except BlockingIOError:
            break
        if data == b"stop":
            stop.set()
            return None
        fields = data.split()
        if preview_reset is not None and address and len(fields) == 2 and fields[0] == b"preview-reset":
            preview_reset(address, fields[1])
            continue
        if confirm_reset is not None and address and len(fields) == 3 and fields[0] == b"confirm-reset":
            stamp = int(fields[1]) if fields[1].isdigit() else 0
            if stamp and within_ttl(time.monotonic_ns(), stamp, COMMAND_TTL_NS):
                confirm_reset(address, stamp, fields[2])
            continue
        if reset is not None and len(fields) == 3 and fields[0] == b"reset":
            stamp = int(fields[1]) if fields[1].isdigit() else 0
            if stamp and within_ttl(time.monotonic_ns(), stamp, COMMAND_TTL_NS):
                if fields[2] != reset_digest:
                    logging.getLogger("rosout.panda_hardware").warning("Episode reset refused: route digest mismatch")
                    continue
                reset(stamp)
            continue
        if arm and len(fields) in (1, 4) and all(field.isdigit() for field in fields):
            stamp, *task = map(int, fields)
            if stamp > grant_after_ns and within_ttl(time.monotonic_ns(), stamp, COMMAND_TTL_NS):
                if not task or (task[0] > 0 and all(0 <= value <= 255 for value in task[1:])):
                    grant = task
    return grant


def send_reset_preview(channel, address, result):
    try:
        channel.sendto(json.dumps(result, allow_nan=False, separators=(",", ":")).encode("utf-8"), address)
    except OSError as exc:
        if exc.errno == errno.EMSGSIZE:
            with suppress(OSError):
                channel.sendto(b'{"error":"reset route exceeds the local preview message size"}', address)


@contextmanager
def reset_reply_channel():
    private_directory(XYZ_SOCKET.parent)
    with tempfile.TemporaryDirectory(prefix="pr-", dir=XYZ_SOCKET.parent) as directory:
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as channel:
            channel.bind(str(Path(directory) / "reply"))
            channel.connect(str(XYZ_SOCKET))
            yield channel


def read_reset_reply(channel):
    result = json.loads(channel.recv(1024 * 1024))
    if "error" in result:
        raise ValueError(result["error"])
    return result


def request_live_reset_preview(config):
    digest = hashlib.sha256(config.read_bytes()).hexdigest()
    with reset_reply_channel() as channel:
        channel.settimeout(VALIDATOR_TIMEOUT_S + 1)
        channel.send(f"preview-reset {digest}".encode("ascii"))
        return read_reset_reply(channel)


def interactive_reset():
    with reset_reply_channel() as channel:
        channel.settimeout(VALIDATOR_TIMEOUT_S + 2 * STOP_WAIT_S + 3)
        channel.send(b"preview-reset interactive")
        preview = read_reset_reply(channel)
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
            print(json.dumps(read_reset_reply(channel), indent=2))
        except (KeyboardInterrupt, OSError):
            with suppress(OSError):
                channel.send(b"stop")
            raise


def validate_interfaces(state_only, preview_adapter, execute_xyz, execute_task, robotiq_message_type,
                        robotiq_output_type, reset_plan, reset_output_type, policy_hz):
    if execute_xyz and preview_adapter is not None:
        task = getattr(preview_adapter, "policy_task", None)
        if task in STREAM_POLICIES and (not execute_task or reset_plan is not None or
                                        getattr(preview_adapter, "execution_task", None) != task):
            raise ValueError("Unbound Lab-v3 adapter supports controller preview only")
    if preview_adapter is not None and not state_only:
        raise ValueError("action preview requires state-only mode")
    if execute_xyz and (not state_only or preview_adapter is None):
        raise ValueError("XYZ execution requires the network preview interface")
    if execute_task and (not execute_xyz or robotiq_message_type is None):
        raise ValueError("SAC task mode requires Robotiq input and output")
    if reset_plan is not None and (not execute_xyz or robotiq_message_type is None
                                   or (robotiq_output_type or reset_output_type) is None):
        raise ValueError("episode reset requires a Policy execution mode and Robotiq input and output")
    if not 4 <= policy_hz <= 20:
        raise ValueError("policy_hz must be between 4 and 20")
    return execution_mode(state_only, preview_adapter is not None, execute_xyz, execute_task)


def run_controller(ros, string_type, trigger_type, trigger_response, sdk, robot, limits, *,
                   state_only=True, robotiq_message_type=None, preview_adapter=None, execute_xyz=False,
                   robotiq_output_type=None, policy_hz=TASK_HZ, reset_plan=None, reset_output_type=None):
    check_names(ros)
    execute_task = robotiq_output_type is not None
    mode = validate_interfaces(state_only, preview_adapter, execute_xyz, execute_task, robotiq_message_type,
                               robotiq_output_type, reset_plan, reset_output_type, policy_hz)
    print(json.dumps(configuration_summary(limits, mode.value), allow_nan=False), file=sys.stderr, flush=True)
    task_period_ns = round(1e9 / policy_hz)
    policy_task = preview_adapter.policy_task if execute_task else None
    dynamic_gripper = policy_task in DYNAMIC_POLICIES
    fixed = policy_task in FIXED_POLICIES
    windowed = fixed or dynamic_gripper
    if dynamic_gripper and (limits.robotiq_caps is None or limits.pad_offsets_by_width_m is None or
                   tuple(map(tuple, preview_adapter.pads.table)) != limits.pad_offsets_by_width_m):
        raise ValueError("Dynamic gripper requires matching controller geometry and Robotiq limits")
    accepted_steps = None
    if windowed and task_period_ns != preview_adapter.control.period_ns:
        raise ValueError("lab-v3 requires 8 Hz")
    grant_after_ns = 0
    max_increment_m = limits.push_increment_m(task_period_ns) if policy_task == PUSH_TASK else None
    pending = deque(maxlen=1)
    arm, stop, shutdown = threading.Event(), threading.Event(), threading.Event()
    reset_requested = threading.Event() if reset_plan is not None else None
    reset_digest = reset_plan.config_sha256.encode("ascii") if reset_plan is not None else None
    reset_previews = deque(maxlen=1)
    prepared_reset = confirmed_reset = None
    last_reset_request_ns = 0
    resources = []
    controller = None
    xyz_channel = xyz_candidate = xyz_request = None
    final_delay = task_period_ns if windowed else max(task_period_ns, GRIPPER_PERIOD_NS) + int(POLL_S * 1e9)
    progress = TaskProgress(task_period_ns, final_delay)
    arm_sequence = 0
    task_settings = grip_pending = grip_sent = None
    grip_sent_ns = 0
    grip_echo = None

    def interrupted():
        return stop.is_set() or shutdown.is_set() or ros.is_shutdown()

    def request_reset(stamp):
        nonlocal last_reset_request_ns
        if stamp > last_reset_request_ns:
            last_reset_request_ns = stamp
            reset_requested.set()

    reset_callback = request_reset if reset_plan is not None else None

    def queue_reset_preview(address, digest):
        if reset_plan is None:
            send_reset_preview(xyz_channel, address, {"error": "controller has no reset configuration loaded"})
            return
        if digest == b"interactive":
            stop.set()
        reset_previews.append((address, digest))

    def confirm_reset(address, stamp, token):
        nonlocal prepared_reset, confirmed_reset
        if (prepared_reset is None or prepared_reset[:2] != (address, token)
                or controller.status != "stopped" or controller.fault_reason is not None or interrupted()
                or reset_requested.is_set() or stamp <= last_reset_request_ns):
            send_reset_preview(xyz_channel, address, {"error": "reset preview is no longer available"})
            return
        confirmed_reset = (address, prepared_reset[2])
        prepared_reset = None
        request_reset(stamp)

    def xyz_interrupted():
        poll_xyz_access(xyz_channel, None, stop, reset=reset_callback, reset_digest=reset_digest)
        return interrupted() or preview_sub.get_num_connections() != 1

    def send_grip_target(position):
        nonlocal grip_sent, grip_sent_ns, grip_echo
        if position == grip_sent:
            return True
        try:
            if dynamic_gripper and (xyz_interrupted() or not grip_health(time.monotonic_ns())):
                raise RuntimeError("Dynamic gripper feedback or authorization lost")
            output = robotiq_output_type(rACT=1, rGTO=1, rATR=0, rPR=position,
                                         rSP=task_settings[0], rFR=task_settings[1])
            grip_sent, grip_sent_ns = position, time.monotonic_ns()
            gripper_pub.publish(output)
            if dynamic_gripper:
                grip_echo = TargetEcho(position, grip_sent_ns)
                controller.diagnostics.event("INFO", "robotiq_sent", rPR=position, sent_ns=grip_sent_ns)
            return True
        except Exception:
            controller.log.exception("Robotiq task target submission failed")
            controller.stop("robotiq_step_failed")
            return False

    paused_grip = None

    def hold_registration(request, now):
        nonlocal paused_grip
        if (not windowed or controller.status != "moving" or not progress.remaining
                or request.session_id != controller.session_id or request.policy_task != policy_task
                or request.task_start_sequence != arm_sequence
                or request.state_sequence <= max(controller.last_command_sequence, controller.pause_anchor)
                or not any(seq == request.state_sequence and 0 <= now - stamp <= 200_000_000
                           for seq, stamp, _ in recent)):
            return
        try:
            first = controller.pause_started is None
            controller.registration_hold(now, request.state_sequence)
            if first and dynamic_gripper:
                controller.pause_grip_ready = False
                paused_grip = None
                if grip_echo is not None and grip_echo.ack_ns is None:
                    controller.diagnostics.event("INFO", "pause_waiting_for_echo", rPR=grip_sent,
                                                 sent_ns=grip_sent_ns)
        except Exception:
            controller.log.exception("Perception pause arm stop submission failed")
            controller.stop("controlled_stop_failed")

    def supervise_registration_grip(now):
        nonlocal paused_grip
        # The arm is already braking. Keep the original rPR deadline and
        # never treat the previous target's feedback as a stop confirmation.
        if paused_grip is None:
            if grip_echo is None:
                raise RuntimeError("Missing gripper command at pause")
            if grip_echo.ack_ns is None:
                return False
            grip = RegistrationGrip(controller.gripper_sample, grip_sent, grip_sent_ns, now)
            if grip.moving:
                stop_robotiq(gripper_pub, robotiq_output_type, grip_sent, *task_settings)
            paused_grip = grip
        return paused_grip.observe(controller.gripper_sample, now)

    def handle_action(task_active, now):
        nonlocal last_preview_sequence, xyz_candidate, xyz_request, grip_pending, accepted_steps
        nonlocal paused_grip, grip_sent
        try:
            request = decode(pending.popleft())
            if isinstance(request, RegistrationHold):
                if task_active:
                    hold_registration(request, now)
                return None
            if not isinstance(request, ActionPreview):
                raise ValueError("expected an action_preview message")
        except (ValueError, RecursionError, OverflowError) as exc:
            if policy_task in MEASURED_POLICIES and controller.diagnostics.open:
                controller.diagnostics.action_events["invalid_action"] += 1
                controller.diagnostics.event("ERROR", "invalid_action")
            ros.logwarn(f"Panda preview: {exc}")
            return None
        grip_hold = None
        resuming = controller.pause_started is not None
        if resuming or request.resume_sequence is not None:
            if (not resuming or controller.pause_sequence is None
                    or request.resume_sequence != controller.pause_sequence
                    or request.state_sequence <= controller.pause_anchor
                    or not any(seq == request.state_sequence and 0 <= now - stamp <= 200_000_000
                               for seq, stamp, _ in recent)):
                return None
        if not request.execute_xyz:
            reply, last_preview_sequence = preview_action(
                controller, preview_adapter, request, recent, last_preview_sequence,
            )
            return reply
        if execute_xyz and not execute_task and request == xyz_request:
            progress.last_message_ns = time.monotonic_ns()
            return None
        if execute_task and request.task:
            if not task_active or not progress.remaining:
                return None
            # A live success cap can only shorten the local grant. Commit it
            # with an accepted action, never on a stale or rejected preview.
            remaining = progress.remaining
            if request.stop_step is not None:
                if not windowed or accepted_steps is None or request.stop_step <= accepted_steps:
                    return None
                remaining = min(remaining, request.stop_step - accepted_steps)
            # The arm uses fresh measured feedback independently of rPR. Never
            # replace an unacknowledged goal or replay a deferred finger command.
            if dynamic_gripper and grip_echo is not None and not resuming:
                stamp = next((t for seq, t, _ in reversed(recent) if seq == request.state_sequence), None)
                if stamp is None or not 0 <= now - stamp <= 200_000_000:
                    controller.diagnostics.action_events["stale_dynamic_state"] += 1
                    return None
                if grip_echo.ack_ns is None:
                    grip_hold = "awaiting_echo"
                elif grip_echo.delayed and stamp < grip_echo.ack_ns:
                    grip_hold = "pre_echo_state"
                if grip_hold and remaining == 1:
                    controller.diagnostics.pre_echo_skips += 1
                    return None
            skipped = request.state_sequence <= controller.last_command_sequence
            if policy_task in MEASURED_POLICIES:
                controller.diagnostics.skipped(now, skipped)
            if skipped:
                return None
        if not execute_xyz or request.task != execute_task:
            return None

        reply, candidate = submit_xyz_action(
            controller, xyz_adapter, request, recent, arm_sequence, xyz_interrupted,
            max_increment_m=max_increment_m, finish_task=execute_task and not windowed and progress.remaining == 1,
        )
        if candidate is None:
            if execute_task and reply["rejection_reason"] != "expired_or_unknown_xyz_state":
                # Only a consumed first authorization with no SDK attempt can end
                # via the rejection receipt alone. Never infer this from a timeout.
                no_motion = (windowed and controller.status == "disarmed"
                             and controller.command is None and grip_sent is None
                             and controller.diagnostics.open and controller.diagnostics.accepted == 0
                             and controller.diagnostics.submissions == 0)
                controller.stop("task_action_rejected")
                if no_motion and controller.fault_reason == "task_action_rejected":
                    reply.update(rejected_before_motion=True, final_controller_state=controller.status,
                                 failed_check=controller.diagnostics.failed_check)
                if xyz_adapter.policy_task in MEASURED_POLICIES:
                    controller.log.warning("Reach action refused: %s", json.dumps(reply, allow_nan=False))
        elif execute_task:
            submitted_ns = time.monotonic_ns()
            if resuming:
                if paused_grip is not None and paused_grip.moving:
                    grip_sent = None  # force an explicit fresh target even if rPR is unchanged
                paused_grip = None
                reply["pause_duration_ms"] = (submitted_ns - controller.pause_started) / 1e6
                controller.pause_started = controller.pause_sequence = controller.pause_position = None
                controller.log.info("Perception recovery complete, resumed after %.1f ms", reply["pause_duration_ms"])
            progress.remaining = remaining
            interval, arm_interval = progress.accept(submitted_ns, reply["arm_submitted"])
            if windowed:
                accepted_steps += 1
            if windowed and not progress.remaining:
                controller.diagnostics.window_due_ns = progress.next_ns
            xyz_adapter.accept(candidate)
            # Fixed-closed Lab-v3 monitors the pre-positioned tool without commanding a squeeze.
            if dynamic_gripper:
                requested = candidate.candidate_robotiq_rpr
                if grip_hold:
                    controller.diagnostics.action_events[grip_hold] += 1
                else:
                    unchanged = requested == grip_sent
                    if not send_grip_target(requested):
                        reply.update(accepted=False, rejection_reason="robotiq_step_failed")
                        grip_hold = "failed"
                    else:
                        grip_hold = "unchanged" if unchanged else "sent"
                reply.update(gripper_dispatch=grip_hold, active_robotiq_rpr=grip_sent)
                if windowed and not progress.remaining and grip_hold != "failed":
                    record_final_grip(controller.gripper_sample, time.monotonic_ns(), "submitted")
            elif not fixed:
                grip_pending = candidate.candidate_robotiq_rpr
            if request.stop_step is not None:
                reply["stop_step"] = accepted_steps + progress.remaining
            reply.update(task_steps_remaining=progress.remaining,
                         target_robotiq_rpr=candidate.candidate_robotiq_rpr, policy_hz=policy_hz,
                         action_update_hz=1e9 / interval if interval else None,
                         arm_submission_hz=1e9 / arm_interval if arm_interval else None)
        else:
            xyz_candidate = candidate
            xyz_request, progress.last_message_ns = request, time.monotonic_ns()
        return reply

    def grip_health(now):
        return (gripper_fresh(controller.gripper_sample, now)
                and gripper_pub.get_num_connections() == gripper_sub.get_num_connections() == 1)

    def record_final_grip(sample, now, phase, issue=None):
        info = sample if isinstance(sample, dict) else {}
        entry = dict(phase=phase, rPR=grip_sent, sent_ns=grip_sent_ns,
                     command=dict(rACT=1, rGTO=1, rATR=0, rPR=grip_sent, rSP=task_settings[0], rFR=task_settings[1]),
                     feedback_ns=info.get("host_observed_monotonic_ns"),
                     registers=info.get("registers"), problem=gripper_problem(sample),
                     elapsed_ms=(now - progress.last_message_ns) / 1e6, issue=issue)
        previous = controller.diagnostics.final_gripper
        if not previous or (phase, entry["feedback_ns"], issue) != (
                previous["phase"], previous["feedback_ns"], previous["issue"]):
            controller.diagnostics.event("INFO", "robotiq_final", **entry)
        controller.diagnostics.final_gripper = entry

    def window_check(last_grip):
        poll_xyz_access(xyz_channel, None, stop, reset=reset_callback, reset_digest=reset_digest)
        sample = controller.gripper_sample
        now = time.monotonic_ns()
        issue = None
        if preview_sub.get_num_connections() != 1:
            issue = "xyz_action_sender_disconnected"
        elif interrupted():
            issue = "stop_requested"
        elif (not gripper_fresh(sample, now)
              or gripper_pub.get_num_connections() != 1 or gripper_sub.get_num_connections() != 1):
            issue = "robotiq_stop_unconfirmed"
        elif dynamic_gripper:
            issue = grip_echo.observe(sample, now, grip_sent_ns + task_period_ns, controller.diagnostics.event)
            outcome, _ = grip_outcome(sample, last_grip, grip_sent_ns)
            final_deadline = progress.last_message_ns + ROBOTIQ_ACK_TIMEOUT_NS
            if not issue:
                if outcome == "opening_contact":
                    issue = "robotiq_opening_contact"
                elif now >= controller.deadline_ns:
                    issue = "motion_completion_timeout"
                elif (grip_echo.ack_ns is None or outcome not in ("at_target", "closing_contact")
                      or sample["host_observed_monotonic_ns"] > final_deadline):
                    issue = ("gripper_pending" if now < final_deadline
                             else "robotiq_stop_unconfirmed")
        elif not lab_closed(sample, now):
            issue = "lab_reach_gripper_not_closed"
        if dynamic_gripper:
            record_final_grip(sample, now, "after_arm_stop", issue)
        return issue

    def stop_gripper():
        nonlocal grip_pending, grip_sent
        grip_pending = None
        if fixed:
            sample = controller.gripper_sample
            if lab_closed(sample, time.monotonic_ns()):
                return "at_target", sample["registers"]["gPO"]
            return "stop_unconfirmed", None
        if grip_sent is None:
            return None, None
        position, sample = grip_sent, controller.gripper_sample
        status, actual = grip_outcome(sample, grip_sent, grip_sent_ns)
        grip_sent = None
        if status in ("at_target", "closing_contact"):
            return status, actual
        if (paused_grip is not None and paused_grip.moving and gripper_fresh(sample, time.monotonic_ns())
                and sample["registers"]["gPR"] == position and sample["registers"]["gGTO"] == 0
                and sample["host_observed_monotonic_ns"] > paused_grip.start):
            return "stop_requested", actual
        if (gripper_pub.get_num_connections() == 1 and isinstance(sample, dict)
                and sample["registers"]["gACT"] == 1):
            try:
                stop_robotiq(gripper_pub, robotiq_output_type, position, *task_settings)
                return "stop_requested", actual
            except Exception:
                controller.log.exception("Robotiq task stop submission failed")
        return "stop_unconfirmed", actual

    def reset_interrupted():
        poll_xyz_access(xyz_channel, None, stop)
        return interrupted()

    def publish_reset_state(state):
        state_pub.publish(encode(replace(state, controller_status="stopped")))

    def reset_gripper_idle():
        sample = controller.gripper_sample
        if (not gripper_fresh(sample, time.monotonic_ns())
                or gripper_pub.get_num_connections() != 1 or gripper_sub.get_num_connections() != 1):
            raise RuntimeError("reset requires fresh Robotiq feedback and one driver")
        registers = sample["registers"]
        return (registers["gGTO"], registers["gOBJ"]) != (1, 0)

    def preview_reset(address, digest):
        nonlocal prepared_reset
        interactive = digest == b"interactive"

        def read():
            publish = publish_reset_state if interactive else lambda state: state_pub.publish(encode(state))
            read_reset_state(controller, reset_interrupted, publish)

        try:
            if not interactive and digest != reset_digest:
                raise ValueError("reset preview configuration digest mismatch")
            if (controller.status not in ("disarmed", "stopped") or controller.fault_reason is not None
                    or arm.is_set() or task_settings is not None or interrupted()):
                raise ValueError("reset preview requires an idle controller with no active policy authorization")
            result, prepared = prepare_reset_preview(
                controller, reset_plan, interactive, read, reset_gripper_idle,
            )
            if interactive:
                token = uuid.uuid4().hex
                prepared_reset = (address, token.encode("ascii"), prepared)
                result.update(confirmation_token=token, waypoint_timeout_s=limits.timeout)
        except (ValueError, RuntimeError) as exc:
            result = {"error": str(exc)}
        send_reset_preview(xyz_channel, address, result)

    def restore_reset_gripper(monitor):
        submitted = False

        def mark_submitted():
            nonlocal submitted
            if reset_interrupted():
                raise RuntimeError("Robotiq reset submission interrupted")
            submitted = True

        output_type = robotiq_output_type or reset_output_type
        try:
            return gripper_move(ros, gripper_sub, gripper_pub, lambda: controller.gripper_sample,
                                output_type, *reset_plan.gripper, monitor=lambda: monitor(submitted),
                                on_submit=mark_submitted)
        except BaseException:
            if submitted:
                try:
                    check_gripper_owner(ros)
                    if gripper_pub.get_num_connections() != 1:
                        raise RuntimeError("Robotiq stop connection unavailable")
                    stop_robotiq(gripper_pub, output_type, *reset_plan.gripper)
                except Exception:
                    controller.log.exception("Robotiq reset stop could not be submitted")
                controller.stop("reset_gripper_unconfirmed")
            raise

    try:
        if execute_xyz:
            xyz_adapter = deepcopy(preview_adapter)
            xyz_adapter.reset()
            private_directory(XYZ_SOCKET.parent)
            xyz_channel = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
            resources.append(xyz_channel.close)
            xyz_channel.bind(str(XYZ_SOCKET))
            resources.append(lambda: XYZ_SOCKET.unlink(missing_ok=True))
            xyz_channel.setblocking(False)
        publishers = []
        topics = (STATE, RECEIPT, RESULT) if not state_only else (STATE,)
        if execute_xyz:
            topics += (RESULT,)
        for name in topics:
            publisher = ros.Publisher(name, string_type, queue_size=1 if name == STATE else 8)
            publishers.append(publisher)
            resources.append(publisher.unregister)
        state_pub = publishers[0]

        def publish_result(result):
            nonlocal xyz_candidate
            if xyz_candidate is not None:
                if result.status == "completed":
                    xyz_adapter.accept(xyz_candidate)
                xyz_candidate = None
            publishers[-1].publish(encode(result))

        controller = Controller(sdk, robot, limits, publish_result, mode=mode,
                                stop_gripper=stop_gripper if execute_task else None)

        if policy_task in MEASURED_POLICIES:
            diag = controller.diagnostics
            diag.period_ns = task_period_ns
            diag.geometry_adapter = preview_adapter
            try:
                diag.events = EventLog(controller.log)
                resources.append(diag.events.close)
                diag.event("INFO", "controller_started", controller_session_id=controller.session_id,
                           policy_task=policy_task)
            except Exception:
                diag.events = None

        def request_arm(_):
            if controller.status != "disarmed" or interrupted():
                return trigger_response(False, "controller is not available for arming")
            arm.set()
            return trigger_response(True, "arm requested; wait for armed state")

        def request_stop(_):
            stop.set()
            return trigger_response(True, "stop requested; check state and motion result")

        ros.on_shutdown(shutdown.set)
        if state_only and robotiq_message_type is not None:
            gripper_sub = ros.Subscriber(
                ROBOTIQ_INPUT, robotiq_message_type, controller.receive_gripper, queue_size=1,
            )
            resources.append(gripper_sub.unregister)
        if execute_task or reset_plan is not None:
            check_gripper_topics(ros)
            gripper_pub = ros.Publisher(ROBOTIQ_OUTPUT, robotiq_output_type or reset_output_type, queue_size=1)
            resources.append(gripper_pub.unregister)
        if preview_adapter is not None:
            recent = deque(maxlen=64)
            last_preview_sequence = 0
            preview_pub = ros.Publisher(ACTION_PREVIEW_RESULT_TOPIC, string_type, queue_size=1)
            resources.append(preview_pub.unregister)
            def receive_preview(msg):
                # Count before latest-only replacement. Registration hold messages
                # and read-only previews are not action requests.
                if dynamic_gripper and controller.diagnostics.open:
                    try:
                        request = decode(msg.data)
                    except (ValueError, RecursionError, OverflowError):
                        request = None
                    if (isinstance(request, ActionPreview) and request.execute_xyz and request.task
                            and request.session_id == controller.session_id and request.policy_task == policy_task):
                        controller.diagnostics.received_actions += 1
                pending.append(msg.data)

            preview_sub = ros.Subscriber(
                ACTION_PREVIEW_TOPIC, string_type, receive_preview, queue_size=1,
            )
            resources.append(preview_sub.unregister)
        if not state_only:
            resources.append(ros.Subscriber(
                COMMAND, string_type, lambda msg: pending.append(msg.data), queue_size=1,
            ).unregister)
            for name, handler in ((ARM, request_arm), (STOP, request_stop)):
                resources.append(ros.Service(name, trigger_type, handler).shutdown)
        while not shutdown.is_set() and not ros.is_shutdown():
            grant = None
            if xyz_channel is not None:
                grant = poll_xyz_access(xyz_channel, controller.status == "disarmed" and task_settings is None, stop,
                                        grant_after_ns=grant_after_ns, reset=reset_callback, reset_digest=reset_digest,
                                        preview_reset=queue_reset_preview, confirm_reset=confirm_reset)
                if windowed and grant and grant[0] > CONTROL["horizon"]:
                    ros.logwarn("Authorization exceeds Lab-v3 horizon")
                    grant = None
                if dynamic_gripper and grant and any(value > cap for value, cap in zip(grant[1:], limits.robotiq_caps)):
                    ros.logwarn("Authorization exceeds Robotiq speed or force limits")
                    grant = None
                if grant is not None and bool(grant) == execute_task:
                    arm.set()
            if stop.is_set():
                controller.stop()
                arm.clear()
                task_settings = None
                prepared_reset = None
                if confirmed_reset is not None:
                    send_reset_preview(xyz_channel, confirmed_reset[0], {"error": "episode reset interrupted"})
                    confirmed_reset = None
                if reset_requested is not None:
                    reset_requested.clear()
                stop.clear()
            if reset_requested is not None and reset_requested.is_set():
                reset_requested.clear()
                address, prepared = confirmed_reset or (None, None)
                confirmed_reset = prepared_reset = None
                arm.clear()
                pending.clear()
                if controller.fault_reason is not None:
                    ros.logwarn(f"Panda episode reset refused: {controller.fault_reason}")
                    if address:
                        send_reset_preview(xyz_channel, address, {"error": controller.fault_reason})
                    continue
                publish_reset_state(controller.state())
                controller.stop()  # Finish the active policy under its original session.
                task_settings = grip_pending = grip_sent = xyz_request = xyz_candidate = None
                progress.remaining = progress.next_ns = 0
                recent.clear()
                preview_adapter.reset()
                xyz_adapter.reset()
                if controller.fault_reason is None:
                    controller.session_id = uuid.uuid4().hex
                    controller.last_command_sequence = controller.last_command_timestamp = 0
                    state_pub.publish(encode(controller.state()))
                    try:
                        check_gripper_owner(ros)
                        outcome, position = execute_episode_reset(
                            controller, reset_plan, reset_interrupted, publish_reset_state,
                            reset_gripper_idle, restore_reset_gripper, prepared,
                        )
                        controller.log.info("Episode reset complete, Robotiq %s at gPO=%d", outcome, position)
                        reply = {"status": controller.status, "robotiq_status": outcome, "gripper_gpo": position}
                    except (ValueError, RuntimeError) as exc:
                        ros.logwarn(f"Panda episode reset failed: {exc}")
                        reply = {"error": str(exc)}
                    finally:
                        pending.clear()
                        poll_xyz_access(xyz_channel, None, stop)
                        state_pub.publish(encode(controller.state()))
                else:
                    ros.logwarn(f"Panda episode reset refused: {controller.fault_reason}")
                    reply = {"error": controller.fault_reason}
                if address:
                    send_reset_preview(xyz_channel, address, reply)
                continue
            controller.read()
            if reset_previews:
                preview_reset(*reset_previews.popleft())
            waiting_for_echo = False
            feedback = controller.gripper_sample
            now = time.monotonic_ns()
            # Observe the command before a concurrent registration hold can
            # replace its echo with the stop response. No blocking ROS waits.
            if (dynamic_gripper and task_settings is not None and grip_sent is not None
                    and controller.status == "moving" and paused_grip is None):
                if windowed and not progress.remaining:
                    record_final_grip(feedback, now, "braking_pending")
                if not gripper_fresh(feedback, now):
                    controller.stop("robotiq_feedback_unavailable")
                else:
                    fault = grip_echo.observe(feedback, now, grip_sent_ns + task_period_ns, controller.diagnostics.event)
                    if fault:
                        controller.stop(fault)
                    waiting_for_echo = grip_echo.ack_ns is None
            # Keep the independent sender watchdog active even while waiting.
            if execute_xyz and controller.status == "moving" and (
                    (disconnected := preview_sub.get_num_connections() != 1)
                    or (not controller.finishing_task
                        and time.monotonic_ns() - (controller.pause_heartbeat if controller.pause_started is not None
                                                  else progress.last_message_ns) >= XYZ_HEARTBEAT_TIMEOUT_NS)):
                controller.diagnostics.fail("xyz_action_sender_disconnected",
                                            "sender connection count != 1" if disconnected else "accepted action timeout")
                controller.stop("xyz_action_sender_disconnected")
            # Handle registration ahead of normal action cadence and contact
            # classification. It can only request a controlled stop, never a move.
            if (windowed and task_settings is not None and controller.status == "moving" and pending
                    and not interrupted() and grip_health(now)):
                try:
                    candidate = decode(pending[-1])
                except (ValueError, RecursionError, OverflowError):
                    candidate = None
                if isinstance(candidate, RegistrationHold):
                    hold_registration(candidate, now)
            if task_settings is not None and controller.status in ("armed", "moving"):
                if not grip_health(now):
                    controller.stop("robotiq_feedback_unavailable")
                elif fixed and not lab_closed(controller.gripper_sample, now):
                    controller.stop("lab_reach_gripper_not_closed")
                elif dynamic_gripper and controller.pause_started is not None:
                    try:
                        controller.pause_grip_ready = supervise_registration_grip(now)
                    except Exception as exc:
                        controller.log.error("Registration pause: %s", exc)
                        controller.stop("perception_pause_gripper_unsafe")
                elif grip_sent is not None and grip_outcome(controller.gripper_sample, grip_sent, grip_sent_ns)[0] == "opening_contact":
                    controller.stop("robotiq_opening_contact")
            if (not state_only or execute_xyz) and not interrupted():
                controller.supervise(policy_task=policy_task)
                if arm.is_set():
                    arm.clear()
                    if execute_task and task_settings is None:
                        try:
                            check_gripper_owner(ros)
                            sample = controller.gripper_sample
                            if (not grip_health(time.monotonic_ns())
                                    or (sample["registers"]["gGTO"] == 1 and sample["registers"]["gOBJ"] == 0)):
                                raise RuntimeError("task requires one ready, stationary Robotiq driver")
                        except Exception as exc:
                            ros.logwarn(f"Panda task refused: {exc}")
                            continue
                        if xyz_interrupted():
                            continue
                        steps, *task_settings = grant
                        pending.clear()
                        accepted_steps = None
                        progress.authorize(steps)
                        grip_sent_ns = 0
                        grip_echo = None
                        paused_grip = None
                        grip_sent = grip_pending = None
                        xyz_request = None
                        xyz_adapter.reset()
                    issue = controller.arm(policy=preview_adapter.policy_task if execute_xyz else None,
                                           steps=progress.remaining if execute_task else None)
                    if issue is not None:
                        ros.logwarn(f"Panda arm refused: {issue}")
                        task_settings = None
                    elif execute_xyz:
                        arm_sequence = controller.sequence
                        if windowed:
                            accepted_steps = 0
                        # The sample read on this tick predates the grant. Publish armed with the next sample.
                        shutdown.wait(POLL_S)
                        continue
                elif not state_only and pending:
                    publishers[1].publish(encode(controller.submit(pending.popleft(), interrupted)))
                elif task_settings is not None and controller.status == "moving" and (not waiting_for_echo or windowed):
                    if windowed and progress.completion_due(now):
                        last_grip = grip_sent
                        if dynamic_gripper:
                            record_final_grip(controller.gripper_sample, now, "arm_stop_due")
                        controller.stop(window_check=lambda: window_check(last_grip))
                        grant_after_ns = time.monotonic_ns()
                        pending.clear()
                        recent.clear()
                        xyz_adapter.reset()
                        task_settings = grip_pending = grip_sent = None
                        progress = TaskProgress(task_period_ns, final_delay)
                        # Publish a new measurement on the next tick, never the pre-stop Move sample.
                        shutdown.wait(POLL_S)
                        continue
                    elif progress.completion_due(now) and controller.final_idle_confirmed:
                        controller.stop(task_finished=True)
                    elif grip_pending is not None and now - grip_sent_ns >= GRIPPER_PERIOD_NS and not xyz_interrupted():
                        send_grip_target(grip_pending)
                        grip_pending = None
            if task_settings is not None and controller.status not in ("armed", "moving"):
                task_settings = None
            state = controller.state()
            if (windowed and state.valid and state.controller_status == "disarmed"
                    and state.fault_reason is None and state.measurement.robot_mode == "Idle"):
                endpoint = lab_open if dynamic_gripper else lab_closed
                if endpoint(controller.gripper_sample, time.monotonic_ns()):
                    state = replace(state, start_policy=policy_task)
            # This measurement precedes any command handled below. Keep the final count
            # visible on fresh disarmed samples after a confirmed stop.
            if windowed and accepted_steps is not None:
                state = replace(state, task_steps=accepted_steps, task_start_sequence=arm_sequence,
                                pause_sequence=controller.pause_sequence)
            if preview_adapter is not None:
                task_active = task_settings is not None
                if state.valid and (state.measurement.robot_mode == "Idle" or
                                    (task_active and state.measurement.robot_mode == "Move")):
                    recent.append((state.sequence, controller.sample.host_observed_monotonic_ns, state.measurement))
                else:
                    recent.clear()
                    preview_adapter.reset()
                    if execute_xyz and controller.status == "disarmed":
                        xyz_adapter.reset()
                # Final actions must submit their own gripper goal. Keep the
                # latest-only slot intact until the previous echo arrives.
                arm_due = not waiting_for_echo or (dynamic_gripper and progress.remaining > 1)
                if (pending and arm_due and not interrupted() and (not task_active or now >= progress.next_ns)
                        and not (windowed and controller.status == "armed"
                                 and controller.waiting_for_rest(time.monotonic_ns()))):
                    reply = handle_action(task_active, now)
                    if reply is not None:
                        if reply.get("rejected_before_motion"):
                            state = replace(state, controller_status=controller.status, fault_reason=controller.fault_reason)
                        preview_pub.publish(json.dumps(reply, allow_nan=False))
            state_pub.publish(encode(state))
            wait_s = POLL_S
            if windowed and task_settings is not None:
                wait_s = progress.window_wait_ns(time.monotonic_ns(), round(POLL_S * 1e9)) / 1e9
            elif task_settings is not None:
                remaining_s = (progress.next_ns - time.monotonic_ns()) / 1e9
                if remaining_s > 0:
                    wait_s = max(POLL_S / 2, min(wait_s, remaining_s))
            shutdown.wait(wait_s)
    finally:
        try:
            if controller is not None:
                controller.stop()
        finally:
            shutdown.set()
            for close in reversed(resources):
                close()


def send_target(ros, string_type, target, *, request_arm=None):
    """Use one state subscription and optionally request exactly one arm."""
    check_names(ros)
    target = finite_vector(target, 3, "target_base_m")
    pending = deque(maxlen=1)
    pub = ros.Publisher(COMMAND, string_type, queue_size=1)
    sub = None
    state = None
    arm_state = None
    try:
        sub = ros.Subscriber(STATE, string_type, lambda msg: pending.append(msg.data), queue_size=1)
        deadline = time.monotonic() + SEND_WAIT_S
        while time.monotonic() < deadline and not ros.is_shutdown():
            try:
                raw = pending.popleft()
            except IndexError:
                pass
            else:
                state = decode(raw)
                if not isinstance(state, RobotState):
                    raise ValueError("unexpected state message")
                if state.controller_status in ("fault", "stopped", "closed"):
                    reason = f": {state.fault_reason}" if state.fault_reason else ""
                    raise RuntimeError(f"Panda controller is {state.controller_status}{reason}")
                if arm_state is not None and state.session_id != arm_state.session_id:
                    raise RuntimeError("Panda controller session changed after arm request")
            now = time.time_ns()
            if (state is None or not state.valid or state.measurement.cartesian_velocity_base is None
                    or not 0 <= now - state.timestamp_ns <= COMMAND_TTL_NS
                    or pub.get_num_connections() != 1):
                time.sleep(POLL_S)
                continue
            if request_arm is not None:
                if state.controller_status != "disarmed":
                    raise RuntimeError(f"arm request requires disarmed state, got {state.controller_status}")
                response = request_arm()
                if not response.success:
                    raise RuntimeError(f"Panda arm refused: {response.message}")
                arm_state, request_arm = state, None
                deadline = time.monotonic() + SEND_WAIT_S
            elif (state.controller_status == "armed"
                  and (arm_state is None or state.sequence > arm_state.sequence)):
                orientation = state.measurement.commanded_ee_quaternion_base_xyzw
                if orientation is None or state.measurement.robot_mode != "Idle":
                    raise ValueError("controller state lacks a stationary commanded orientation")
                command = RobotCommand(state.session_id, now, now, COMMAND_TTL_NS, target, orientation)
                # Retain the publisher while rospy sends its asynchronous queue.
                pub.publish(encode(command))
                time.sleep(0.1)
                return command
            time.sleep(POLL_S)
        if ros.is_shutdown():
            raise RuntimeError("ROS shut down before command submission")
        if state is None:
            raise RuntimeError(f"no messages received on {STATE}")
        if pub.get_num_connections() != 1:
            raise RuntimeError(f"expected one command subscriber, got {pub.get_num_connections()}")
        issue = stationary_issue(state.measurement.joint_velocities_rad_s) if state.valid else None
        detail = f", {issue}" if issue is not None else ""
        raise RuntimeError(
            f"no fresh armed Panda state (last status={state.controller_status}, valid={state.valid}{detail})"
        )
    finally:
        if sub is not None:
            sub.unregister()
        pub.unregister()


def register_byte(value):
    try:
        number = int(value)
    except ValueError:
        raise argparse.ArgumentTypeError("expected a register integer from 0 to 255") from None
    if not 0 <= number <= 255:
        raise argparse.ArgumentTypeError("expected a register integer from 0 to 255")
    return number


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    serve = modes.add_parser("serve")
    serve.add_argument("--reviewed-home", default="")
    serve.add_argument("--limits", type=lambda value: Path(value) if value else None)
    serve.add_argument("--confirm-fci-and-collision-settings", action="store_true", required=True)
    serve.add_argument("--ros-mode", choices=("local", "state-only", "action-xyz", "action-task"), default="state-only")
    serve.add_argument("--robotiq-feedback", choices=("true", "false"), default="false")
    serve.add_argument("--lab-task", default="", help="Lab-v3 task, or reach for built-in state-only limits")
    serve.add_argument("--action-preview-config", help="use the existing ROS Policy YAML for action targets")
    serve.add_argument("--policy-hz", type=float, default=TASK_HZ, help="continuous task decision limit (4–20 Hz)")
    serve.add_argument("--reset-config", help="opt in to a locally authorized episode reset route JSON")
    access = modes.add_parser("xyz-access", help="authorize or stop Policy execution locally")
    operation = access.add_mutually_exclusive_group(required=True)
    operation.add_argument("--authorize-xyz", action="store_true", help="confirm site approval for this XYZ trial")
    operation.add_argument("--authorize-motion-test", type=int, choices=(2, 8, 64, 200),
                           help=f"authorize one motion test with Robotiq rSP={MOTION_TEST_RSP}, rFR={MOTION_TEST_RFR}")
    operation.add_argument("--authorize-task", type=int, nargs=3, metavar=("STEPS", "SPEED", "FORCE"),
                           help="authorize one bounded 4D task with approved Robotiq byte settings")
    operation.add_argument("--stop", action="store_true", help="request a stop and revoke the authorization")
    reset = modes.add_parser("reset", help="preview or locally authorize one episode reset")
    reset_mode = reset.add_mutually_exclusive_group(required=True)
    reset_mode.add_argument("--interactive", action="store_true", help="stop, preview, and confirm the loaded reset route")
    reset_mode.add_argument("--dry-run", action="store_true", help="preview a route without authorizing motion")
    reset_mode.add_argument("--authorize", action="store_true", help="authorize one reset using the loaded local route")
    reset.add_argument("--config", type=Path, help="the reset JSON loaded by the controller")
    reset.add_argument("--limits", type=Path, help="the controller's approved hardware limits JSON")
    reset.add_argument("--start-ee-base-m", type=float, nargs=3, metavar="M", help="measured start pose for dry run")
    reset.add_argument("--commanded-ee-base-m", type=float, nargs=3, metavar="M", help="commanded start pose for dry run")
    reset.add_argument("--ee-quaternion-base-xyzw", type=float, nargs=4, metavar="Q", help="commanded orientation for dry run")
    send = modes.add_parser("send")
    send.add_argument("--target-base-m", type=float, nargs=3, required=True, metavar="M")
    send.add_argument("--arm", action="store_true", help="explicitly request one arm after ROS is ready")
    gripper = modes.add_parser("gripper", help="preview or submit one approved Robotiq position")
    gripper.add_argument("--position", type=register_byte, required=True, metavar="RPR")
    gripper.add_argument("--speed", type=register_byte, required=True, metavar="RSP")
    gripper.add_argument("--force", type=register_byte, required=True, metavar="RFR")
    gripper.add_argument("--execute", action="store_true",
                         help="confirm site approval for these exact values and exclusive driver control")
    args, launch_args = parser.parse_known_args(argv)
    if launch_args and (args.mode != "serve" or any(
        item != "__name:=panda_hardware_controller" and not item.startswith("__log:=") for item in launch_args
    )):
        parser.error("unrecognized arguments: " + " ".join(launch_args))
    try:
        if args.mode in ("serve", "gripper"):
            load_gripper_profile()
        if args.mode == "reset":
            if args.interactive:
                if any(value is not None for value in (args.config, args.limits, args.start_ee_base_m,
                                                        args.commanded_ee_base_m, args.ee_quaternion_base_xyzw)):
                    parser.error("interactive reset uses the controller's state, loaded route, and loaded limits")
                interactive_reset()
                return 0
            if args.config is None:
                parser.error("--config is required for reset --dry-run or --authorize")
            if args.dry_run:
                if args.start_ee_base_m is None:
                    if any(value is not None for value in (args.limits, args.commanded_ee_base_m, args.ee_quaternion_base_xyzw)):
                        parser.error("live reset preview uses the controller's state and loaded limits")
                    result = request_live_reset_preview(args.config)
                else:
                    if args.limits is None:
                        parser.error("manual reset preview requires --limits")
                    limits = Limits.load(args.limits)
                    plan = ResetPlan.load(args.config, limits)
                    start = finite_vector(args.start_ee_base_m, 3, "measured start")
                    commanded = finite_vector(args.commanded_ee_base_m or start, 3, "commanded start")
                    orientation = unit_quaternion(args.ee_quaternion_base_xyzw or plan.orientation, "commanded start quaternion")
                    result = plan.preview(start, commanded, orientation, limits)
                print(json.dumps(result, indent=2))
            else:
                if any(value is not None for value in (args.limits, args.start_ee_base_m, args.commanded_ee_base_m,
                                                        args.ee_quaternion_base_xyzw)):
                    parser.error("reset --authorize uses the live controller state and its loaded limits")
                private_directory(XYZ_SOCKET.parent)
                digest = hashlib.sha256(args.config.read_bytes()).hexdigest()
                data = f"reset {time.monotonic_ns()} {digest}".encode("ascii")
                with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as channel:
                    channel.settimeout(1.0)
                    channel.sendto(data, str(XYZ_SOCKET))
                print("Local reset requested. Check the controller log and wait for disarmed state.")
            return 0
        if args.mode == "xyz-access":
            private_directory(XYZ_SOCKET.parent)
            task = args.authorize_task or []
            if args.authorize_motion_test is not None:
                task = [args.authorize_motion_test, MOTION_TEST_RSP, MOTION_TEST_RFR]
                print(f"运动测试授权 {task[0]} 步，Robotiq rSP={task[1]}，rFR={task[2]}", flush=True)
            if task and (task[0] <= 0 or any(not 0 <= value <= 255 for value in task[1:])):
                parser.error("task needs positive STEPS and SPEED/FORCE bytes in [0, 255]")
            data = b"stop" if args.stop else " ".join(map(str, [time.monotonic_ns(), *task])).encode("ascii")
            with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as channel:
                channel.settimeout(1.0)
                channel.sendto(data, str(XYZ_SOCKET))
            print("Local stop requested" if args.stop else "Local Policy authorization requested; wait for armed state")
            return 0
        manual_gripper = args.mode == "gripper"
        if manual_gripper and not args.execute:
            print(f"Dry run: Robotiq rPR={args.position}, rSP={args.speed}, rFR={args.force}")
            return 0
        networked = args.mode == "serve" and args.ros_mode != "local"
        execute_task = args.mode == "serve" and args.ros_mode == "action-task"
        if args.mode == "serve" and not 4 <= args.policy_hz <= 20:
            parser.error("--policy-hz must be between 4 and 20")
        execute_xyz = execute_task or (args.mode == "serve" and args.ros_mode == "action-xyz")
        preview_adapter = None
        reset_plan = None
        limits = None
        if args.mode == "serve":
            if args.reset_config and not execute_xyz:
                raise ValueError("reset configuration requires action-xyz or action-task ROS mode")
            if args.ros_mode == "state-only" and args.lab_task:
                if args.limits is not None:
                    raise ValueError("Built-in Lab-v3 state-only cannot override --limits")
                expected, limits = load_lab_controller(args.lab_task, None)
                if args.action_preview_config:
                    preview_adapter = load_preview_adapter(Path(args.action_preview_config), state_only=True)
                    if (preview_adapter.policy_task != expected.policy_task or
                            (expected.pads and preview_adapter.pads.calibration_id != expected.pads.calibration_id) or
                            (not expected.pads and tuple(preview_adapter.tcp_offset_in_ee) != limits.tcp_offset_ee_m)):
                        raise ValueError("Built-in preview requires matching task and TCP geometry")
                    if args.robotiq_feedback != "true":
                        raise ValueError("Built-in Lab-v3 preview requires Robotiq feedback")
            elif args.lab_task:
                if not execute_task or args.action_preview_config or args.reset_config:
                    raise ValueError("Object tasks require action-task without reset or preview overrides")
                if args.limits:
                    raise ValueError("Lab-v3 execution uses built-in limits")
                preview_adapter, limits = load_lab_controller(args.lab_task, None)
            elif args.action_preview_config:
                if not networked:
                    raise ValueError("action preview requires a network ROS mode")
                preview_adapter = load_preview_adapter(Path(args.action_preview_config),
                                                       state_only=args.ros_mode == "state-only")
                if preview_adapter.policy_task in LAB_POLICY_IDS.values() and not execute_xyz:
                    if args.policy_hz != preview_adapter.control.policy_hz:
                        raise ValueError("Lab-v3 preview requires 8 Hz")
                    if args.limits is None:
                        raise ValueError("Lab-v3 preview requires site limits")
                    limits = Limits.load(args.limits, reach_only=True)
            elif execute_task and args.limits is None:
                preview_adapter, limits = load_lab_controller("reach", None)
            if execute_task and preview_adapter is not None and preview_adapter.policy_task == LAB_REACH_TASK:
                if args.limits or args.reset_config:
                    raise ValueError("lab-v3 action-task uses fixed limits and independent reset")
                if limits is None:
                    limits = Limits.lab_reach()
            elif limits is None and args.limits is None:
                parser.error("Provide --limits or select built-in Lab-v3 Reach with --lab-task reach")
            if (preview_adapter is not None and preview_adapter.policy_task in MEASURED_POLICIES
                    and args.policy_hz != preview_adapter.control.policy_hz):
                raise ValueError(f"Policy requires --policy-hz {preview_adapter.control.policy_hz}")
            if execute_xyz and preview_adapter is None:
                raise ValueError("Policy execution requires the existing Policy YAML")
            reach = execute_xyz and preview_adapter.policy_task in MEASURED_POLICIES
            reach_only = (preview_adapter is not None and preview_adapter.policy_task in MEASURED_POLICIES
                          and (execute_task or not execute_xyz) and not args.reset_config)
            if limits is None and (reach or reach_only or args.reset_config):
                limits = Limits.load(args.limits, require_approved_dynamics=reach, reach_only=reach_only)
            if reach and preview_adapter.policy_task in LAB_POLICY_IDS.values():
                if not execute_task:
                    raise ValueError("lab-v3 execution requires action-task with gripper feedback")
                if args.limits or args.reset_config:
                    raise ValueError("Lab-v3 execution uses built-in limits and independent reset")
                validate_lab_start(limits)
            if args.reset_config:
                reset_plan = ResetPlan.load(Path(args.reset_config), limits)
        robotiq_message_type = robotiq_output_type = None
        serve_feedback = (execute_task or reset_plan is not None
                          or (args.mode == "serve" and args.robotiq_feedback == "true"))
        if manual_gripper or serve_feedback:
            if serve_feedback and not networked:
                raise ValueError("Robotiq feedback requires a network ROS mode")
            try:
                from robotiq_2f_gripper_control.msg import Robotiq2FGripper_robot_input as robotiq_message_type
                if manual_gripper or execute_task or reset_plan is not None:
                    from robotiq_2f_gripper_control.msg import Robotiq2FGripper_robot_output as robotiq_output_type
            except ImportError as exc:
                raise RuntimeError("source the existing Robotiq driver Catkin setup to load its messages") from exc
        check_ros_transport(networked=networked or manual_gripper)
        import rospy
        if manual_gripper:
            rospy.init_node("panda_manual_gripper", argv=[sys.argv[0]], anonymous=True,
                            disable_rosout=True, disable_rostime=True)
            status, actual = send_gripper(rospy, robotiq_message_type, robotiq_output_type,
                                          args.position, args.speed, args.force)
            print(f"Robotiq {status}: rPR={args.position}, gPO={actual}")
            return 0
        from std_msgs.msg import String

        rospy.init_node("panda_hardware_controller" if args.mode == "serve" else "panda_manual_target",
                        argv=[sys.argv[0], *launch_args], anonymous=args.mode == "send",
                        disable_rosout=True, disable_rostime=True)
        if args.mode == "serve":
            from std_srvs.srv import Trigger, TriggerResponse

            check_names(rospy)
            if limits is None:
                limits = Limits.load(args.limits)
            address = os.environ.get("PANDA_ROBOT_ADDRESS", "").strip()
            if not address:
                raise ValueError("set PANDA_ROBOT_ADDRESS locally")
            if args.reviewed_home:
                if (not execute_task or args.reviewed_home != (args.lab_task or "reach")
                        or args.limits or args.reset_config or args.action_preview_config):
                    raise ValueError("Reviewed Home task and built-in controller must match")
                sdk, robot = open_robot(limits, address, reviewed_task=args.reviewed_home)
            else:
                sdk, robot = open_robot(limits, address)
            reset_options = {} if reset_plan is None else dict(reset_plan=reset_plan, reset_output_type=robotiq_output_type)
            run_controller(rospy, String, Trigger, TriggerResponse, sdk, robot, limits,
                           state_only=networked, robotiq_message_type=robotiq_message_type,
                           preview_adapter=preview_adapter, execute_xyz=execute_xyz,
                           robotiq_output_type=robotiq_output_type if execute_task else None, policy_hz=args.policy_hz,
                           **reset_options)
        else:
            request_arm = None
            if args.arm:
                from std_srvs.srv import Trigger

                rospy.wait_for_service(ARM, timeout=3)
                request_arm = rospy.ServiceProxy(ARM, Trigger)
            command = send_target(rospy, String, args.target_base_m, request_arm=request_arm)
            print(f"Submitted {command.session_id}/{command.sequence}; see /panda_hardware/receipt and /panda_hardware/result")
        return 0
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print(f"panda_hardware_controller: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
