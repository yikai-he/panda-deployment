#!/usr/bin/env python3
"""Franky ROS1 endpoint for Lab-v3 task execution, telemetry and action previews."""

import argparse
import json
import os
import sys
import threading
import time
from collections import deque
from copy import deepcopy
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from panda_deployment.control_protocol import (
    ACTION_PREVIEW_RESULT_TOPIC, ACTION_PREVIEW_TOPIC, HARDWARE_RESULT_TOPIC, HARDWARE_STATE_TOPIC, THRESHOLD_TOPIC,
    PUSH_TASK, REACH_TASK, LAB_REACH_TASK,
    ActionPreview, RegistrationHold, MotionResult, RobotCommand, RobotMeasurement, decode, encode,
    COMMAND_TTL_NS, finite_vector,
)
from panda_deployment.lab_site import check_ros_transport
from panda_deployment.lab_tasks import CONTROL, HARDWARE_POLICIES, HOME_TASKS, FIXED_POLICIES, DYNAMIC_POLICIES, LAB_POLICY_IDS, STREAM_POLICIES
from panda_deployment.cartesian_home import HOME
from panda_deployment.reach_warnings import EventLog
from panda_deployment.contact_trace import ContactTrace
from panda_deployment.task_progress import TaskProgress
from panda_deployment.diagnostics import configuration_summary
from panda_deployment.franky_motion import (
    Limits, POLL_S, check_motion_safety, check_reach_target, check_translation,
    open_robot,
)
from panda_deployment.controller import (
    Controller, ExecutionMode, ARM_WINDOW_NS, MEASURED_POLICIES, XYZ_HEARTBEAT_TIMEOUT_NS,
    load_lab_controller, preview_action, submit_xyz_action, validate_lab_start,
)
from panda_deployment.gripper import (
    TaskGripper, ROBOTIQ_INPUT, ROBOTIQ_OUTPUT, ROBOTIQ_MAX_AGE_NS,
    check_gripper_owner, check_gripper_topics, gripper_fresh,
    lab_closed, lab_open, load_gripper_profile, send_gripper,
)
from panda_deployment.perception.transforms import transform_point
from panda_deployment import controller_ipc as ipc


STATE = HARDWARE_STATE_TOPIC
RESULT = HARDWARE_RESULT_TOPIC
MOTION_TEST_RSP = 255
MOTION_TEST_RFR = 5
TASK_HZ = 8.0


def check_names(ros):
    if any(ros.resolve_name(name) != name for name in (
            STATE, RESULT, ACTION_PREVIEW_TOPIC, ACTION_PREVIEW_RESULT_TOPIC)):
        raise ValueError("hardware topics cannot be remapped")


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


def validate_interfaces(preview_adapter, robotiq_message_type, robotiq_output_type, policy_hz):
    if robotiq_output_type is None:
        return ExecutionMode.PREVIEW if preview_adapter is not None else ExecutionMode.STATE_ONLY
    task = getattr(preview_adapter, "policy_task", None)
    if task not in HARDWARE_POLICIES or robotiq_message_type is None:
        raise ValueError("Execution requires a Lab-v3 hardware task and Robotiq feedback")
    if task in STREAM_POLICIES and getattr(preview_adapter, "execution_task", None) != task:
        raise ValueError("Unbound Lab-v3 adapter supports controller preview only")
    if policy_hz != CONTROL["control_freq"] or preview_adapter.control.period_ns != round(1e9 / policy_hz):
        raise ValueError("lab-v3 requires 8 Hz")
    return ExecutionMode.TASK


def run_controller(ros, string_type, sdk, robot, limits, *, robotiq_message_type=None, preview_adapter=None,
                   robotiq_output_type=None, policy_hz=TASK_HZ, trace_dir=None):
    check_names(ros)
    mode = validate_interfaces(preview_adapter, robotiq_message_type, robotiq_output_type, policy_hz)
    execute_task = mode is ExecutionMode.TASK
    print(json.dumps(configuration_summary(limits, mode.value), allow_nan=False), file=sys.stderr, flush=True)
    task_period_ns = round(1e9 / policy_hz)
    policy_task = preview_adapter.policy_task if execute_task else None
    dynamic_gripper = policy_task in DYNAMIC_POLICIES
    fixed = policy_task in FIXED_POLICIES
    if dynamic_gripper and (limits.robotiq_caps is None or limits.pad_offsets_by_width_m is None or
                   tuple(map(tuple, preview_adapter.pads.table)) != limits.pad_offsets_by_width_m):
        raise ValueError("Dynamic gripper requires matching controller geometry and Robotiq limits")
    accepted_steps = None
    grant_after_ns = 0
    pending = deque(maxlen=1)
    stop, shutdown = threading.Event(), threading.Event()
    resources = []
    controller = None
    xyz_channel = None
    progress = TaskProgress(task_period_ns, task_period_ns)
    arm_sequence = 0
    grip = None

    def interrupted():
        return stop.is_set() or shutdown.is_set() or ros.is_shutdown()

    def xyz_interrupted():
        ipc.poll_xyz_access(xyz_channel, None, stop)
        return interrupted() or preview_sub.get_num_connections() != 1

    def hold_registration(request, now):
        if (controller.status != "moving" or not progress.remaining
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
                grip.begin_pause()
        except Exception:
            controller.log.exception("Perception pause arm stop submission failed")
            controller.stop("controlled_stop_failed")

    def handle_action(task_active, now):
        nonlocal last_preview_sequence, accepted_steps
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
        if not execute_task or not request.task or not task_active or not progress.remaining:
            return None
        # A live success cap can only shorten the local grant. Commit it
        # with an accepted action, never on a stale or rejected preview.
        remaining = progress.remaining
        if request.stop_step is not None:
            if accepted_steps is None or request.stop_step <= accepted_steps:
                return None
            remaining = min(remaining, request.stop_step - accepted_steps)
        # The arm uses fresh measured feedback independently of rPR. Never
        # replace an unacknowledged goal or replay a deferred finger command.
        if dynamic_gripper and grip.echo is not None and not resuming:
            stamp = next((t for seq, t, _ in reversed(recent) if seq == request.state_sequence), None)
            if stamp is None or not 0 <= now - stamp <= 200_000_000:
                controller.diagnostics.action_events["stale_dynamic_state"] += 1
                return None
            grip_hold = grip.echo.hold_reason(stamp)
            if grip_hold and remaining == 1:
                controller.diagnostics.pre_echo_skips += 1
                return None
        skipped = request.state_sequence <= controller.last_command_sequence
        if policy_task in MEASURED_POLICIES:
            controller.diagnostics.skipped(now, skipped)
        if skipped:
            return None

        reply, candidate = submit_xyz_action(controller, xyz_adapter, request, recent, arm_sequence, xyz_interrupted)
        if candidate is None:
            if reply["rejection_reason"] != "expired_or_unknown_xyz_state":
                # Only a consumed first authorization with no SDK attempt can end
                # via the rejection receipt alone. Never infer this from a timeout.
                no_motion = (controller.status == "disarmed"
                             and controller.command is None and grip.sent is None
                             and controller.diagnostics.open and controller.diagnostics.accepted == 0
                             and controller.diagnostics.submissions == 0)
                controller.stop("task_action_rejected")
                if no_motion and controller.fault_reason == "task_action_rejected":
                    reply.update(rejected_before_motion=True, final_controller_state=controller.status,
                                 failed_check=controller.diagnostics.failed_check)
                if xyz_adapter.policy_task in MEASURED_POLICIES:
                    controller.log.warning("Reach action refused: %s", json.dumps(reply, allow_nan=False))
        else:
            submitted_ns = time.monotonic_ns()
            if resuming:
                grip.resume()
                reply["pause_duration_ms"] = (submitted_ns - controller.pause_started) / 1e6
                controller.pause_started = controller.pause_sequence = controller.pause_position = None
                controller.log.info("Perception recovery complete, resumed after %.1f ms", reply["pause_duration_ms"])
            progress.remaining = remaining
            interval, arm_interval = progress.accept(submitted_ns, reply["arm_submitted"])
            accepted_steps += 1
            if not progress.remaining:
                controller.diagnostics.window_due_ns = progress.next_ns
            xyz_adapter.accept(candidate)
            grip.dispatch(candidate.candidate_robotiq_rpr, reply, submitted_ns, grip_hold)
            if request.stop_step is not None:
                reply["stop_step"] = accepted_steps + progress.remaining
            reply.update(task_steps_remaining=progress.remaining,
                         target_robotiq_rpr=candidate.candidate_robotiq_rpr, policy_hz=policy_hz,
                         action_update_hz=1e9 / interval if interval else None,
                         arm_submission_hz=1e9 / arm_interval if arm_interval else None)
        return reply

    def grip_health(sample, now):
        return (gripper_fresh(sample, now)
                and gripper_pub.get_num_connections() == gripper_sub.get_num_connections() == 1)

    def window_check(last_grip):
        ipc.poll_xyz_access(xyz_channel, None, stop)
        sample = controller.gripper_sample
        now = time.monotonic_ns()
        issue = None
        if preview_sub.get_num_connections() != 1:
            issue = "xyz_action_sender_disconnected"
        elif interrupted():
            issue = "stop_requested"
        return grip.final_check(sample, now, last_grip, issue)

    def stop_gripper():
        if fixed:
            sample = controller.gripper_sample
            if lab_closed(sample, time.monotonic_ns()):
                return "at_target", sample["registers"]["gPO"]
            return "stop_unconfirmed", None
        return grip.stop() if grip is not None else (None, None)

    try:
        if execute_task:
            xyz_adapter = deepcopy(preview_adapter)
            xyz_adapter.reset()
            xyz_channel = ipc.bind_controller(resources)
        publishers = []
        topics = (STATE, RESULT) if execute_task else (STATE,)
        for name in topics:
            publisher = ros.Publisher(name, string_type, queue_size=1 if name == STATE else 8)
            publishers.append(publisher)
            resources.append(publisher.unregister)
        state_pub = publishers[0]

        def publish_result(result):
            publishers[-1].publish(encode(result))
            if result.status == "failed" and controller.contact_trace is not None:
                controller.contact_trace.failed_result = result

        controller = Controller(sdk, robot, limits, publish_result, mode=mode,
                                stop_gripper=stop_gripper if execute_task else None)

        if execute_task and trace_dir is not None:
            try:
                controller.contact_trace = ContactTrace(trace_dir, preview_adapter)
                try:
                    reports = ros.Publisher(THRESHOLD_TOPIC, string_type, queue_size=2)
                    resources.append(reports.unregister)
                    controller.contact_trace.publish_report = reports.publish
                finally:
                    resources.append(controller.contact_trace.close)
            except Exception:
                controller.log.exception("Contact trace unavailable")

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
        ros.on_shutdown(shutdown.set)
        if robotiq_message_type is not None:
            gripper_sub = ros.Subscriber(
                ROBOTIQ_INPUT, robotiq_message_type, controller.receive_gripper, queue_size=1,
            )
            resources.append(gripper_sub.unregister)
        if execute_task:
            check_gripper_topics(ros)
            gripper_pub = ros.Publisher(ROBOTIQ_OUTPUT, robotiq_output_type, queue_size=1)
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
        while not shutdown.is_set() and not ros.is_shutdown():
            grant = None
            if xyz_channel is not None:
                grant = ipc.poll_xyz_access(xyz_channel, controller.status == "disarmed" and grip is None, stop,
                                            grant_after_ns=grant_after_ns)
                if grant and grant[0] > CONTROL["horizon"]:
                    ros.logwarn("Authorization exceeds Lab-v3 horizon")
                    grant = None
                if dynamic_gripper and grant and any(value > cap for value, cap in zip(grant[1:], limits.robotiq_caps)):
                    ros.logwarn("Authorization exceeds Robotiq speed or force limits")
                    grant = None
            if stop.is_set():
                controller.stop()
                grant = None
                grip = None
                stop.clear()
            controller.read()
            waiting_for_echo = False
            feedback = controller.gripper_sample
            now = time.monotonic_ns()
            # Observe the command before a concurrent registration hold can
            # replace its echo with the stop response. No blocking ROS waits.
            if grip is not None and controller.status == "moving":
                waiting_for_echo = grip.poll_echo(feedback, now)
            # Keep the independent sender watchdog active even while waiting.
            if execute_task and controller.status == "moving" and (
                    (disconnected := preview_sub.get_num_connections() != 1)
                    or (time.monotonic_ns() - (controller.pause_heartbeat if controller.pause_started is not None
                                                  else progress.last_message_ns) >= XYZ_HEARTBEAT_TIMEOUT_NS)):
                controller.diagnostics.fail("xyz_action_sender_disconnected",
                                            "sender connection count != 1" if disconnected else "accepted action timeout")
                controller.stop("xyz_action_sender_disconnected")
            # Handle registration ahead of normal action cadence and contact
            # classification. It can only request a controlled stop, never a move.
            if (grip is not None and controller.status == "moving" and pending
                    and not interrupted() and grip_health(controller.gripper_sample, now)):
                try:
                    candidate = decode(pending[-1])
                except (ValueError, RecursionError, OverflowError):
                    candidate = None
                if isinstance(candidate, RegistrationHold):
                    hold_registration(candidate, now)
            if grip is not None and controller.status in ("armed", "moving"):
                grip.supervise(now)
            if execute_task and not interrupted():
                controller.supervise(policy_task=policy_task)
                if grant:
                    try:
                        check_gripper_owner(ros)
                        sample = controller.gripper_sample
                        if (not grip_health(controller.gripper_sample, time.monotonic_ns())
                                or (sample["registers"]["gGTO"] == 1 and sample["registers"]["gOBJ"] == 0)):
                            raise RuntimeError("task requires one ready, stationary Robotiq driver")
                    except Exception as exc:
                        ros.logwarn(f"Panda task refused: {exc}")
                        continue
                    if xyz_interrupted():
                        continue
                    steps, *settings = grant
                    pending.clear()
                    accepted_steps = None
                    progress.authorize(steps)
                    grip = TaskGripper(controller, gripper_pub, robotiq_output_type, settings, progress,
                                       dynamic=dynamic_gripper, fixed=fixed, healthy=grip_health,
                                       interrupted=xyz_interrupted)
                    xyz_adapter.reset()
                    issue = controller.arm(policy=policy_task, steps=progress.remaining)
                    if issue is not None:
                        ros.logwarn(f"Panda arm refused: {issue}")
                        grip = None
                    else:
                        arm_sequence = controller.sequence
                        accepted_steps = 0
                        # The sample read on this tick predates the grant. Publish armed with the next sample.
                        shutdown.wait(POLL_S)
                        continue
                elif grip is not None and controller.status == "moving" and progress.completion_due(now):
                    last_grip = grip.sent
                    if dynamic_gripper:
                        grip.record_final(controller.gripper_sample, now, "arm_stop_due")
                    controller.stop(window_check=lambda: window_check(last_grip))
                    grant_after_ns = time.monotonic_ns()
                    pending.clear()
                    recent.clear()
                    xyz_adapter.reset()
                    grip = None
                    progress = TaskProgress(task_period_ns, task_period_ns)
                    # Publish a new measurement on the next tick, never the pre-stop Move sample.
                    shutdown.wait(POLL_S)
                    continue
            if grip is not None and controller.status not in ("armed", "moving"):
                grip = None
            state = controller.state()
            if (execute_task and state.valid and state.controller_status == "disarmed"
                    and state.fault_reason is None and state.measurement.robot_mode == "Idle"):
                endpoint = lab_open if dynamic_gripper else lab_closed
                if endpoint(controller.gripper_sample, time.monotonic_ns()):
                    state = replace(state, start_policy=policy_task)
            # This measurement precedes any command handled below. Keep the final count
            # visible on fresh disarmed samples after a confirmed stop.
            if accepted_steps is not None:
                state = replace(state, task_steps=accepted_steps, task_start_sequence=arm_sequence,
                                pause_sequence=controller.pause_sequence)
            if preview_adapter is not None:
                task_active = grip is not None
                if state.valid and (state.measurement.robot_mode == "Idle" or
                                    (task_active and state.measurement.robot_mode == "Move")):
                    recent.append((state.sequence, controller.sample.host_observed_monotonic_ns, state.measurement))
                else:
                    recent.clear()
                    preview_adapter.reset()
                    if execute_task and controller.status == "disarmed":
                        xyz_adapter.reset()
                # Final actions must submit their own gripper goal. Keep the
                # latest-only slot intact until the previous echo arrives.
                arm_due = not waiting_for_echo or (dynamic_gripper and progress.remaining > 1)
                if (pending and arm_due and not interrupted() and (not task_active or now >= progress.next_ns)
                        and not (controller.status == "armed"
                                 and controller.waiting_for_rest(time.monotonic_ns()))):
                    reply = handle_action(task_active, now)
                    if reply is not None:
                        if reply.get("rejected_before_motion"):
                            state = replace(state, controller_status=controller.status, fault_reason=controller.fault_reason)
                        preview_pub.publish(json.dumps(reply, allow_nan=False))
            state_pub.publish(encode(state))
            wait_s = POLL_S
            if grip is not None:
                wait_s = progress.window_wait_ns(time.monotonic_ns(), round(POLL_S * 1e9)) / 1e9
            shutdown.wait(wait_s)
    finally:
        try:
            if controller is not None:
                controller.stop()
        finally:
            shutdown.set()
            for close in reversed(resources):
                close()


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
    serve.add_argument("--ros-mode", choices=("state-only", "action-task"), default="state-only")
    serve.add_argument("--robotiq-feedback", choices=("true", "false"), default="false")
    serve.add_argument("--lab-task", default="", help="Lab-v3 task, or reach for built-in state-only limits")
    serve.add_argument("--action-preview-config", help="use the existing ROS Policy YAML for action targets")
    serve.add_argument("--policy-hz", type=float, default=TASK_HZ, help="Lab-v3 task execution requires 8 Hz")
    serve.add_argument("--reset-config", help="retired, must be empty")
    access = modes.add_parser("xyz-access", help="authorize or stop Policy execution locally")
    operation = access.add_mutually_exclusive_group(required=True)
    operation.add_argument("--authorize-motion-test", type=int, choices=(2, 8, 64, 200),
                           help=f"authorize one motion test with Robotiq rSP={MOTION_TEST_RSP}, rFR={MOTION_TEST_RFR}")
    operation.add_argument("--authorize-task", type=int, nargs=3, metavar=("STEPS", "SPEED", "FORCE"),
                           help="authorize one bounded 4D task with approved Robotiq byte settings")
    operation.add_argument("--stop", action="store_true", help="request a stop and revoke the authorization")
    reset = modes.add_parser("reset", help="offline route preview only")
    reset.add_argument("--dry-run", action="store_true", required=True)
    reset.add_argument("--config", type=Path, help="offline route JSON")
    reset.add_argument("--limits", type=Path, help="the controller's approved hardware limits JSON")
    reset.add_argument("--start-ee-base-m", type=float, nargs=3, metavar="M", help="measured start pose for dry run")
    reset.add_argument("--commanded-ee-base-m", type=float, nargs=3, metavar="M", help="commanded start pose for dry run")
    reset.add_argument("--ee-quaternion-base-xyzw", type=float, nargs=4, metavar="Q", help="commanded orientation for dry run")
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
            from panda_deployment.episode_reset import reset_command
            return reset_command(args, parser)
        if args.mode == "xyz-access":
            ipc.private_directory(ipc.XYZ_SOCKET.parent)
            task = args.authorize_task or []
            if args.authorize_motion_test is not None:
                task = [args.authorize_motion_test, MOTION_TEST_RSP, MOTION_TEST_RFR]
                print(f"Authorized up to {task[0]} steps with Robotiq rSP={task[1]}, rFR={task[2]}", flush=True)
            if not args.stop and not ipc.valid_task(task):
                parser.error("task needs positive STEPS and SPEED/FORCE bytes in [0, 255]")
            data = b"stop" if args.stop else ipc.grant_message(time.monotonic_ns(), task)
            ipc.send_command(data)
            print("Local stop requested" if args.stop else "Local Policy authorization requested; wait for armed state")
            return 0
        manual_gripper = args.mode == "gripper"
        if manual_gripper and not args.execute:
            print(f"Dry run: Robotiq rPR={args.position}, rSP={args.speed}, rFR={args.force}")
            return 0
        execute_task = args.mode == "serve" and args.ros_mode == "action-task"
        preview_adapter = limits = None
        if args.mode == "serve":
            if args.reset_config:
                raise ValueError("Episode reset retired. Use the reviewed Lab Home launcher.")
            if not 4 <= args.policy_hz <= 20:
                parser.error("--policy-hz must be between 4 and 20")
            if execute_task:
                task = args.lab_task or "reach"
                if task not in HOME_TASKS or args.limits or args.action_preview_config:
                    raise ValueError("Execution requires built-in Lab-v3 hardware settings")
                if args.policy_hz != CONTROL["control_freq"]:
                    raise ValueError("Lab-v3 execution requires 8 Hz")
                preview_adapter, limits = load_lab_controller(task, None)
            elif args.lab_task:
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
            elif args.limits is None:
                parser.error("Provide --limits or select built-in Lab-v3 state-only settings")
            elif args.action_preview_config:
                preview_adapter = load_preview_adapter(Path(args.action_preview_config), state_only=True)
                if (preview_adapter.policy_task in MEASURED_POLICIES
                        and args.policy_hz != preview_adapter.control.policy_hz):
                    raise ValueError("Preview frequency must match the policy")
                limits = Limits.load(args.limits, reach_only=preview_adapter.policy_task in MEASURED_POLICIES)
        robotiq_message_type = robotiq_output_type = None
        if manual_gripper or execute_task or args.robotiq_feedback == "true":
            try:
                from robotiq_2f_gripper_control.msg import Robotiq2FGripper_robot_input as robotiq_message_type
                if manual_gripper or execute_task:
                    from robotiq_2f_gripper_control.msg import Robotiq2FGripper_robot_output as robotiq_output_type
            except ImportError as exc:
                raise RuntimeError("source the existing Robotiq driver Catkin setup to load its messages") from exc
        check_ros_transport(networked=True)
        import rospy
        if manual_gripper:
            rospy.init_node("panda_manual_gripper", argv=[sys.argv[0]], anonymous=True,
                            disable_rosout=True, disable_rostime=True)
            status, actual = send_gripper(rospy, robotiq_message_type, robotiq_output_type,
                                          args.position, args.speed, args.force)
            print(f"Robotiq {status}: rPR={args.position}, gPO={actual}")
            return 0
        from std_msgs.msg import String

        rospy.init_node("panda_hardware_controller", argv=[sys.argv[0], *launch_args], anonymous=False,
                        disable_rosout=True, disable_rostime=True)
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
        run_controller(rospy, String, sdk, robot, limits,
                       robotiq_message_type=robotiq_message_type, preview_adapter=preview_adapter,
                       robotiq_output_type=robotiq_output_type, policy_hz=args.policy_hz,
                       trace_dir=Path(__file__).resolve().parents[1] / "outputs" if execute_task else None)
        return 0
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print(f"panda_hardware_controller: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
