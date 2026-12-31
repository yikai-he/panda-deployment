"""Exercise the production Lab controller loop without ROS, SDK or network I/O."""
from collections import deque
from dataclasses import replace
import json
import math
import sys
from pathlib import Path
import threading
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest
from panda_deployment.control_protocol import MotionResult
from panda_deployment import controller as motion_controller, gripper

from scripts import ros_state_reader as client
from panda_deployment.lab_tasks import DYNAMIC_TASKS, OBJECT_TASKS

from helpers.cartesian import frame
from helpers.hardware import Clock, FakeRos
from helpers.replay import summaries
from panda_deployment import franky_motion as fm, franky_readonly
from scripts import panda_hardware_controller as hc

CONFIG = Path(__file__).resolve().parents[1] / "configs/policy_reach_lab.example.yaml"


@pytest.mark.parametrize("paused", [False, True])
def test_sender_deadline_uses_active_heartbeat(monkeypatch, paused):
    controller, sub = Mock(), Mock()
    sub.get_num_connections.return_value = 1
    controller.pause_started = 0 if paused else None
    controller.pause_heartbeat = 100 if paused else 0
    progress = NS(last_message_ns=0 if paused else 100)
    deadline = 100 + hc.XYZ_HEARTBEAT_TIMEOUT_NS
    monkeypatch.setattr(hc, "time", NS(monotonic_ns=Mock(side_effect=[deadline - 1, deadline])))
    hc._check_sender(controller, sub, progress)
    controller.stop.assert_not_called()
    hc._check_sender(controller, sub, progress)
    controller.diagnostics.fail.assert_called_once_with("xyz_action_sender_disconnected", "accepted action timeout")
    controller.stop.assert_called_once_with("xyz_action_sender_disconnected")


@pytest.mark.parametrize("case,reason", [
    ("peak", "task_step_limit"), ("above_peak", "task_step_limit"),
    ("cancel_wait", "stop_requested"), ("spike", "task_step_limit"), ("unstable", "lab_reach_not_stationary"),
    ("planner", "lab_reach_not_stationary"),
    ("hammer_pause_motion", "task_step_limit"), ("hammer_pause_contact", "task_step_limit"),
    ("hammer_pause_pending", "task_step_limit"),
    ("hammer_pause_missing", "robotiq_target_not_acknowledged"),
    ("pause_cancel_braking", "stop_requested"),
    ("pause_cancel_timeout", "controlled_stop_failed"),
    ("hammer_pause_open", "perception_recovery_timeout"),
    ("pause", "task_step_limit"), ("pause_timeout", "perception_recovery_timeout"),
    ("pause_dead", "xyz_action_sender_disconnected"), ("pause_stop", "stop_requested"),
    ("no_rearm", "task_step_limit"), ("preview_only", None), ("zero", "task_step_limit"), ("reverse", "task_step_limit"),
    ("manual", "stop_requested"), ("late_stop", "stop_requested"),
    ("disconnect", "xyz_action_sender_disconnected"), ("grip", "lab_reach_gripper_not_closed"),
    ("fallback", "controlled_stop_failed"), ("moving", "controlled_stop_not_stationary"), ("join", "controlled_stop_failed"),
    ("contact", "motion_supervision_failed"), ("timeout", "motion_completion_timeout"),
    *((task, "task_step_limit") for task in OBJECT_TASKS if task != "push_cube"),
    *((task + "_endpoint", "task_step_limit") for task in DYNAMIC_TASKS),
    ("push_cuboid_trace", "xyz_action_sender_disconnected"),
    *((task + "_stream", "task_step_limit") for task in DYNAMIC_TASKS),
    *((task + "_delayed", "task_step_limit") for task in DYNAMIC_TASKS),
    ("hammer_final_stale", "robotiq_stop_unconfirmed"),
    ("hammer_final_no_ack", "robotiq_target_not_acknowledged"),
    ("hammer_final_cancel", "stop_requested"),
    ("hammer_final_moving", "task_step_limit"),
    ("hammer_final_timeout", "robotiq_stop_unconfirmed"),
    ("hammer_final_fault", "robotiq_stop_unconfirmed"),
    ("hammer_final_open", "robotiq_opening_contact"),
    ("hammer_stale_echo", "robotiq_feedback_unavailable"),
    ("hammer_echo_cancel", "stop_requested"),
    ("hammer_echo_fault", "robotiq_feedback_unavailable"),
    ("hammer_echo_contact", "motion_supervision_failed"),
    ("hammer", "task_step_limit"), ("hammer_open_contact", "robotiq_opening_contact"),
    ("hammer_no_ack", "robotiq_target_not_acknowledged"), ("hammer_horizon", "task_step_limit"),
])
@pytest.mark.parametrize("direct", [False, True])
def test_production_loop(case, reason, rig, monkeypatch, tmp_path, direct):
    # Lab execution must work without the offline route planner and archived tools.
    for module in ("maintenance.episode_reset", "legacy.inference", "legacy.dry_run_sac_control"):
        monkeypatch.setitem(sys.modules, module, None)
    clock, ros, grants = Clock(), FakeRos(), deque()
    for module in (hc, hc.ipc, fm, franky_readonly, motion_controller, gripper):
        monkeypatch.setattr(module, "time", clock)

    class Event(threading.Event):
        def wait(self, timeout):
            clock.sleep(timeout)

    monkeypatch.setattr(hc, "threading", NS(Event=Event, Lock=threading.Lock))
    monkeypatch.setattr(hc.ipc, "XYZ_SOCKET", tmp_path / "fake.sock")
    sock = Mock()
    monkeypatch.setattr(hc.ipc, "socket", sock)
    def receive(_):
        if not grants:
            raise BlockingIOError
        return grants.popleft(), None
    sock.socket.return_value.recvfrom.side_effect = receive
    rows = summaries(monkeypatch)
    adapter = hc.load_preview_adapter(CONFIG)
    adapter.diagnostic_goal_world_m = [.038, .595, .07486837]
    limits = replace(rig.limits, workspace_min=(.2,-.5,.1), measured_ee_speed_limit_m_s=.01,
                     target_error_limit_m=.045, timeout=.25 if case == "timeout" else 60.)
    if direct:
        config = json.loads(rig.site.read_text())
        config.pop("approved_dynamics")
        config.update(relative_dynamics_factor=limits.dynamics.factors,
                      measured_ee_speed_limit_m_s=.01, workspace_min_base_m=limits.workspace_min,
                      motion_timeout_s=limits.timeout, position_limits=dict(config["position_limits"],
                                                                           target_error_limit_m=.045))
        rig.site.write_text(json.dumps(config))
        limits = fm.Limits.load(rig.site, require_approved_dynamics=True, reach_only=True)
    endpoint = case.endswith("_endpoint")
    if endpoint:
        case = case[:-len("_endpoint")]
        monkeypatch.setattr(gripper, "_closed_gpo", 228)
    trace = case == "push_cuboid_trace"
    if trace:
        case = "push_cuboid_stream"
    stream = case.endswith("_stream")
    if stream:
        case = case[:-len("_stream")]
    delayed = case.endswith("_delayed")
    if delayed:
        case = case[:-len("_delayed")]
    hammer = case.startswith("hammer")
    dynamic = hammer or case in DYNAMIC_TASKS
    if case in OBJECT_TASKS or hammer:
        config = json.loads(rig.site.read_text())
        config.update(lab_task=case, tcp_offset_ee_m=[0,0,-.074], measured_ee_speed_limit_m_s=.01,
                      workspace_min_base_m=limits.workspace_min,
                      position_limits=dict(config["position_limits"], target_error_limit_m=.045))
        if dynamic:
            config.pop("tcp_offset_ee_m")
            config.update(lab_task="hammer" if hammer else case, pad_offsets_by_width_m=[[0,0,0,-.08],[.08,0,0,-.06]],
                          tcp_workspace_min_base_m=[.2,-.5,.01], tcp_workspace_max_base_m=[.8,.5,.5],
                          robotiq_max_speed=20, robotiq_max_force=5)
        rig.site.write_text(json.dumps(config))
        adapter, limits = hc.load_lab_controller(config["lab_task"], rig.site)
    robot = rig.robot
    robot.active = False
    robot.poll_motion.side_effect = lambda: not robot.active
    robot.stop.side_effect = lambda: setattr(robot, "active", False)
    switches, receipts, results, commands = [], [], [], []
    def move(motion, *, asynchronous):
        assert asynchronous
        robot.active = motion != "stop"
        if not robot.active:
            switches.append(clock.ns)
            if case.startswith("pause_cancel_"):
                robot.active = True
                grants.append(b"stop")
    robot.move.side_effect = move
    def join(*, timeout):
        if case == "window_close" and delayed and not robot.stop.called:
            clock.sleep(timeout)
            return clock.ns - switches[0] >= 460_000_000
        if case in ("fallback", "pause_cancel_timeout") and not robot.stop.called:
            clock.sleep(timeout)
            return False
        clock.sleep(timeout if case == "join" else .001)
        if case == "late_stop":
            grants.append(b"stop")
        if case == "disconnect":
            ros.publishers.remove(hc.ACTION_PREVIEW_TOPIC)
        if case == "pause_cancel_braking":
            robot.active = False
        return case != "join"
    robot.join_motion.side_effect = join

    waiting_samples = []
    final_case = case.startswith("hammer_final_")

    def state(_):
        # Independent gripper callbacks continue during synchronous arm braking.
        if switches and commands and commands[-1].rGTO and (stream or delayed or final_case):
            elapsed = clock.ns - command_times[-1]
            if final_case or elapsed >= 200_000_000:
                feedback = dict(gACT=1, gSTA=3, gFLT=0, gGTO=1, gPR=commands[-1].rPR,
                                gPO=116, gOBJ=2, gCU=0)
                if final_case:
                    feedback.update(gPO=69, gOBJ=0)
                    if elapsed >= 250_000_000:
                        if case == "hammer_final_cancel":
                            grants.append(b"stop")
                        elif case == "hammer_final_moving":
                            feedback.update(gOBJ=3)
                        elif case == "hammer_final_open":
                            feedback.update(gOBJ=1)
                        elif case == "hammer_final_fault":
                            feedback.update(gFLT=14)
                if case.endswith("_final_no_ack"):
                    feedback.update(gPR=67)
                if case != "hammer_final_stale":
                    ros.subscribers[hc.ROBOTIQ_INPUT](NS(**feedback))
        raw = frame(0, angle=math.pi/2 if case in ("window_open", "window_close") else 0)
        raw.time.to_msec = lambda: clock.ns // 10**6
        raw.robot_mode.name = "Move" if robot.active else "Idle"
        if old and not receipts and case in ("peak", "above_peak", "spike", "unstable", "planner", "cancel_wait"):
            waiting_samples.append(clock.ns)
            if case == "planner":
                raw.O_ddP_EE_c[1] = .01
            elif case == "unstable" or len(waiting_samples) == 1:
                raw.dq[5] = {"peak": -.1, "above_peak": .100001, "unstable": .11, "cancel_wait": .11}.get(case, .0068)
        if case == "moving" and switches:
            raw.dq[0] = .02
        if (case == "contact" and len(receipts) == 2) or (
                case == "hammer_echo_contact" and receipts and clock.ns - receipts[0][1] >= 160_000_000):
            raw.cartesian_contact[0] = 1
            raw.cartesian_collision[0] = 1
            raw.O_F_ext_hat_K = [-21, 0, 0, 0, 0, 0]
        return raw
    type(robot).state = property(state)
    ros.get_name = lambda: "/fake"
    ros.get_master = lambda: NS(getSystemState=lambda: (1, "", [[], [], []]))
    ros.Publisher(hc.ACTION_PREVIEW_TOPIC, str, 1)
    ros.Publisher(hc.ROBOTIQ_INPUT, NS, 1)
    command_times = []
    def on_output(m):
        commands.append(m.data)
        command_times.append(clock.ns)
    ros.Subscriber(hc.ROBOTIQ_OUTPUT, NS, on_output, 1)
    reports = []
    ros.Subscriber(hc.THRESHOLD_TOPIC, str, lambda m: reports.append(json.loads(m.data)), 1)
    ros.Subscriber(hc.RESULT, str, lambda m: results.append(hc.decode(m.data)), 1)
    def receipt(m):
        r = json.loads(m.data)
        if reason == "lab_reach_not_stationary":
            assert not r["accepted"] and r["rejection_reason"] == reason
            assert r["rejected_before_motion"] and r["final_controller_state"] == "fault"
            assert ("joint 6" if case == "unstable" else "commanded Cartesian") in r["failed_check"]
        else:
            assert r["accepted"], r
        receipts.append((r, clock.ns))
        if case == "manual" and not r["task_steps_remaining"]:
            grants.append(b"stop")
    ros.Subscriber(hc.ACTION_PREVIEW_RESULT_TOPIC, str, receipt, 1)
    stream_ticks = []
    # Push 69328d31: GPU send offsets, end-of-bracket ages (rounded ms)
    # and requested finger positions. Robot state and driver latency are synthetic.
    trace_ms = (0, 253, 354, 506, 607, 759, 860, 1012, 1114, 1266, 1367, 1619)
    ages_ms = (102, 75, 34, 56, 73, 76, 59, 65, 82, 98, 60, 76)
    positions = (134, 133, 134, 122, 106, 110, 114, 134, 152, 169, 181, 59)
    state_times = deque(maxlen=32)
    sent_requests, decoded_requests = [], []
    decode = hc.decode

    def counted_decode(wire):
        message = decode(wire)
        if isinstance(message, (hc.ActionPreview, hc.RegistrationHold)):
            decoded_requests.append(wire)
        return message

    def send_request(wire):
        sent_requests.append(wire)
        ros.subscribers[hc.ACTION_PREVIEW_TOPIC](NS(data=wire))

    monkeypatch.setattr(hc, "decode", counted_decode)
    old = None
    retried = False
    def publish(m):
        nonlocal old, retried
        s = hc.decode(m.data)
        assert s.sequence < 2000
        feedback = dict(gACT=1, gGTO=1, gSTA=3, gOBJ=3, gFLT=0,
                        gPR=1 if case == "grip" and receipts else 255, gPO=255, gCU=0)
        if dynamic:
            feedback.update(gPR=0, gPO=3)
            elapsed = clock.ns - command_times[-1] if commands else 0
            if commands and s.controller_status == "moving":
                if case == "hammer_stale_echo":
                    feedback = None
                elif case.startswith("hammer_echo_"):
                    if elapsed >= 160_000_000:
                        if case == "hammer_echo_cancel":
                            grants.append(b"stop")
                        elif case == "hammer_echo_fault":
                            feedback["gFLT"] = 14
                elif (delayed or stream) and elapsed < 200_000_000:
                    # Only the previous target is visible at the first driver read.
                    feedback.update(gPR=commands[-2].rPR if len(commands) > 1 else 0)
                    if not 100_000_000 <= elapsed < 125_000_000:
                        feedback = None
            if (feedback is not None and commands and case not in ("hammer_no_ack", "hammer_pause_missing")
                    and not (case == "hammer_pause_pending" and len(commands) == 1 and elapsed < 225_000_000)
                    and not case.startswith("hammer_echo_") and
                    (not (delayed or stream) or s.controller_status != "moving" or elapsed >= 200_000_000)):
                feedback.update(gPR=commands[-1].rPR, gPO=116, gOBJ=1 if case == "hammer_open_contact" else 2)
                if final_case:
                    feedback.update(gPO=commands[-1].rPR, gOBJ=0 if len(commands) == 2 else 3)
                    if case.endswith("_final_no_ack"):
                        feedback.update(gPR=67)
                if endpoint:
                    feedback.update(gPO=229 if commands[-1].rPR == 254 else 228, gOBJ=3)
                if delayed and len(commands) == 1:
                    feedback.update(gPO=10, gOBJ=3)
                if case in ("hammer_pause_motion", "hammer_pause_pending") and len(receipts) == 1:
                    feedback.update(gGTO=commands[-1].rGTO, gOBJ=0)
                if case == "hammer_pause_open" and s.controller_status == "moving":
                    feedback.update(gOBJ=1)
        if feedback is not None:
            ros.subscribers[hc.ROBOTIQ_INPUT](NS(**feedback))
        if s.sequence == 2:
            if case in ("pause", "button", "hammer", "window_open", "window_close", "push_cuboid"):
                assert s.start_policy == adapter.policy_task
            steps = 200 if case == "no_rearm" else 2
            if endpoint:
                steps = 200
            if stream or case == "hammer_no_ack":
                steps = 200 if trace else 9
            grants.append(hc.ipc.grant_message(s.session_id, clock.ns, [steps, 20, 5]))
        if case == "preview_only":
            assert s.controller_status == "disarmed"
            if s.sequence >= 5:
                ros.closed = True
            return
        if case == "cancel_wait" and waiting_samples:
            if s.controller_status == "stopped":
                ros.closed = True
            else:
                grants.append(b"stop")
            return
        if reason == "lab_reach_not_stationary" and receipts and s.controller_status == "fault":
            ros.closed = True
            return
        if old and not receipts and case in ("peak", "above_peak", "spike", "unstable", "planner"):
            return  # One request, as sent by the standalone test.
        if results and s.controller_status in ("fault","disarmed","stopped"):
            if case == "no_rearm" and not retried:
                assert s.controller_status == "disarmed" and s.measurement.robot_mode == "Idle"
                assert s.task_steps == 200
                assert s.start_policy is None
                retried = True
                grants.append(hc.ipc.grant_message(s.session_id, clock.ns, [1, 20, 5]))
                return
            ros.closed = True
            return
        if s.controller_status not in ("armed", "moving"):
            return
        if retried and s.controller_status == "armed" and old:
            send_request(old)
            old = None
            return
        sign = 0 if case == "zero" else -1 if case == "reverse" and receipts else 1
        action = hc.ActionPreview(s.session_id, s.sequence, "b"*32, [sign]*3+[.5 if dynamic else 1],
                                  True, True, adapter.policy_task,
                                  [0,0,-.074] if case in OBJECT_TASKS and not dynamic else None, None,
                                  adapter.pads.calibration_id if dynamic else None)
        if final_case:
            action = replace(action, action=[sign]*3 + [(69 if receipts else 67)*2/255 - 1])
        if endpoint:
            action = replace(action, stop_step=200 if receipts else 3)
            # f326c786: the last two sent targets were 253 and 254. Follow
            # with a synthetic 255 to exercise strict terminal confirmation.
            if commands and elapsed > 0:
                assert s.measurement.gripper_width_m == 0.
            target = min(253 + len(receipts), 255)
            action = replace(action, action=[sign]*3 + [target*2/255 - 1])
        if trace:
            state_times.append((clock.ns, s.sequence))
            i = len(stream_ticks)
            if (i == len(trace_ms) or (not i and clock.ns - state_times[0][0] < ages_ms[0]*10**6)
                    or (i and clock.ns - stream_ticks[0] < trace_ms[i]*10**6)):
                return
            seq = min(state_times, key=lambda x: abs(clock.ns - x[0] - ages_ms[i]*10**6))[1]
            action = replace(action, state_sequence=seq, action=[sign]*3 + [positions[i]*2/255 - 1])
            stream_ticks.append(clock.ns)
        elif stream:
            # 8 Hz input with two successive driver reads per echo. Each
            # decision requests a distinct opening, never replay a skipped one.
            if stream_ticks and clock.ns < stream_ticks[0] + len(stream_ticks) * 125_000_000:
                return
            stream_ticks.append(clock.ns)
            # Vary X as well so delayed echoes exercise actual arm submissions.
            if hammer and direct and len(stream_ticks) % 2 == 0:
                sign = -1
            action = replace(action, action=[sign, 1, 1] + [(120 + len(stream_ticks))*2/255 - 1])
        if delayed:
            action = replace(action, action=[sign]*3 + ([.5] if receipts else [10*2/255 - 1]))
            # Queue one decision sampled before the first delayed echo.
            if direct and len(commands) == 1 and elapsed >= 200_000_000 and not retried:
                action = replace(action, state_sequence=s.sequence - 1)
                retried = True
        if "pause" in case and len(receipts) == 1:
            if s.controller_status == "armed":
                return
            assert s.task_steps == 1
            if s.pause_sequence:
                assert not robot.active and s.measurement.robot_mode == "Idle"
                if case == "pause_stop":
                    grants.append(b"stop")
                    return
                if case == "pause_dead":
                    return
            if reason == "task_step_limit" and clock.ns - receipts[0][1] > 1_000_000_000:
                assert s.pause_sequence
                action = replace(action, resume_sequence=s.pause_sequence)
            elif s.pause_sequence and s.sequence == s.pause_sequence + 1:
                pass  # untagged action while paused must be discarded
            else:
                action = hc.RegistrationHold(s.session_id, s.sequence, s.task_start_sequence, adapter.policy_task)
        wire = hc.encode(action)
        if not old:
            old = wire
        send_request(wire)
    ros.Subscriber(hc.STATE, str, publish, 1)
    hc.run_controller(ros, str, rig.sdk, robot, limits, robotiq_message_type=NS,
                      preview_adapter=adapter, robotiq_output_type=NS,
                      trace_dir=tmp_path if hammer else None, auto_ready=case != "preview_only")
    assert decoded_requests == sent_requests
    if case == "preview_only":
        assert not grants and not commands and not results and not receipts
        robot.move.assert_not_called()
        return
    if hammer:
        report = json.loads(next(tmp_path.glob("contact_*.json")).read_text())
        assert report["episode"] == rows[0]
        if report["status"] == "fault" and results:
            assert len(reports) == 1
            for key in ("session_id", "timestamp_ns", "command_sequence"):
                assert reports[0][key] == getattr(results[-1], key)
            assert report["threshold_report"] in reports[0]["report"]
            if case == "hammer_no_ack":
                assert "robotiq_ack_timeout" in reports[0]["report"]
        else:
            assert not reports
        events = report["gripper_events"]
        sent = [e for e in events if e["event"] == "robotiq_sent"]
        acks = [e for e in events if e["event"] == "robotiq_ack"]
        assert [(e["command_sequence"], e["sent_ns"], e["rPR"]) for e in sent] == [
            (r["command_sequence"], r["active_gripper_sent_ns"], r["target_robotiq_rpr"])
            for r, _ in receipts if r["gripper_dispatch"] == "sent"]
        if stream:
            assert len(acks) == len(sent) >= 2
            feedback = report["gripper_feedback"]
            assert any(row["gPO_delta"] and row["width_estimated_m"] is not None for row in feedback)
            for cmd, ack in zip(sent, acks):
                assert cmd["sent_ns"] == ack["sent_ns"] < ack["feedback_ns"]
                assert ack["ack_ms"] >= 200
                assert any(row["feedback_ns"] == ack["feedback_ns"] and row["gPR"] == cmd["rPR"]
                           for row in feedback)
            assert all(b["sent_ns"] >= a["feedback_ns"] for a, b in zip(acks, sent[1:]))
            if direct:
                assert any(r["arm_submitted"] and r["gripper_dispatch"] == "awaiting_echo" for r, _ in receipts)
        if case == "hammer_no_ack":
            assert not acks and len(sent) == 1 and events[-1]["event"] == "robotiq_ack_timeout"
    if case == "hammer_echo_contact":
        assert report["status"] == "fault" and report["reason"] == reason
        assert report["peak_abs"]["O_F_ext_hat_K"][0] == 21
        hit = next(s for s in report["samples"] if s["cartesian_contact"][0])
        assert hit["relative_ms"] <= 0 and hit["accepted_steps"] >= 1
        assert hit["target_tcp_base_m"] and hit["tcp_z_error_mm"] is not None
    if case == "cancel_wait":
        assert not robot.move.called and not receipts and not results and not commands
        assert rows[0]["final_controller_state"] == "stopped"
        return
    if reason == "lab_reach_not_stationary":
        assert len(rows) == len(receipts) == 1 and not results
        assert not robot.move.called and not commands
        assert rows[0]["termination_category"] == "start_not_stationary"
        assert rows[0]["arm_submission_count"] == 0 and rows[0]["stop_confirmed"] is None
        return
    if case in ("peak", "spike", "above_peak"):
        assert len(waiting_samples) == (4 if case == "above_peak" else 1)
    assert len(rows) == len(results) == 1
    assert [r.reason for r in results] == [reason]*len(rows)
    assert all(not c.kwargs["return_when_finished"] for c in rig.sdk.CartesianMotion.call_args_list)
    assert results[-1].command_sequence == receipts[-1][0]["command_sequence"]
    if case in ("button", "window_open", "window_close") and not (endpoint or stream or delayed):
        rig.sdk.FinalBrake.assert_called_once()
        rig.sdk.CartesianPoseStopMotion.assert_not_called()
        assert rig.sdk.FinalBrake.call_args.args[0] == limits.dynamics.factors
        assert rig.sdk.FinalBrake.call_args.args[-1] == limits.max_speed
    if case in ("manual", "contact", "pause_cancel_braking", "pause_cancel_timeout"):
        rig.sdk.FinalBrake.assert_not_called()
    if case == "contact":
        assert "collision" in results[-1].detail
    if case == "pause_cancel_braking":
        assert len(switches) == 1 and robot.join_motion.call_count == 1
    if case == "pause_cancel_timeout":
        assert len(switches) == 1 and robot.stop.called
        assert rows[0]["final_controller_state"] == "fault" and not rows[0]["stop_confirmed"]
    if case == "hammer_pause_pending":
        assert switches[0] < command_times[0] + 225_000_000 <= command_times[1]
        assert len(switches) == 2 and len(receipts) == 2
    if case == "hammer_pause_missing":
        assert len(switches) == len(receipts) == 1
        assert 500_000_000 <= command_times[-1] - command_times[0] < 525_000_000
    if case.startswith("pause"):
        assert len(receipts) == (2 if case == "pause" else 1)
        if case == "pause":
            assert receipts[-1][0]["pause_duration_ms"] > 500
    if case == "no_rearm":
        assert [r["accepted_action_count"] for r in rows] == [200]
        assert rows[0]["observed_action_acceptance_hz"] == pytest.approx(8)
        assert retried and not grants
        assert not commands
    if case == "button":
        assert not commands
    if dynamic:
        if final_case:
            assert [c.rPR for c in commands[:2]] == [67, 69]
            assert 125_000_000 <= switches[0] - receipts[-1][1] < 150_000_000
            final = rows[0]["final_gripper"]
            if case.endswith(("timeout", "no_ack")):
                assert 500 <= final["elapsed_ms"] < 525
            elif case.endswith("stale"):
                assert 300 <= final["elapsed_ms"] < 500
            else:
                assert 250 <= final["elapsed_ms"] < 275
            assert final["registers"]["gPO"] == 69
            assert final["command"] == dict(rACT=1, rGTO=1, rATR=0, rPR=69, rSP=20, rFR=5)
            if reason != "task_step_limit":
                assert commands[-1].rGTO == 0 and rows[0]["final_controller_state"] != "disarmed"
            if reason == "task_step_limit":
                assert len(commands) == 2 and results[-1].gripper_status == "at_target"
            return
        if endpoint:
            assert [r["stop_step"] for r, _ in receipts] == [3]*3
            event = rows[0]["last_opening_event"]
            assert event["width_m"] == 0
            assert event["registers"] == dict(gACT=1, gGTO=1, gSTA=3, gOBJ=3, gFLT=0, gPR=254, gPO=229, gCU=0)
            assert [c.rPR for c in commands] == [253, 254, 255]
            assert len(receipts) == 3 and rows[0]["stop_confirmed"]
            assert results[-1].gripper_status == "at_target"
            assert rows[0]["dynamic_tcp"]["feedback_width"]["width_m"] == 0.
            return
        if trace:
            assert len(receipts) == len(trace_ms)
            assert rows[0]["action_flow"]["received"] == len(trace_ms)
            assert rows[0]["observed_action_acceptance_hz"] > 6
            assert rows[0]["primary_failure_reason"] == "accepted action timeout"
            assert 500 <= rows[0]["time_since_last_accepted_action_ms"] < 525
            return
        if stream:
            assert len(receipts) == 9
            assert rows[0]["stop_confirmed"]
            assert rows[0]["observed_action_acceptance_hz"] > 7
            assert rows[0]["dynamic_timing"]["echo_count"] == len(commands)
            assert all(b-a >= 200_000_000 for a, b in zip(command_times, command_times[1:]))
            assert receipts[1][0]["gripper_dispatch"] == "awaiting_echo"
            assert receipts[1][0]["active_robotiq_rpr"] == 121
            assert receipts[-1][0]["gripper_dispatch"] == "sent"
            assert [c.rPR for c in commands] == [
                r["target_robotiq_rpr"] for r, _ in receipts if r["gripper_dispatch"] == "sent"]
            flow = rows[0]["action_flow"]
            assert flow["received"] >= flow["accepted"] == 9
            assert flow["received_hz"] == pytest.approx(flow["discarded_hz"] + flow["accepted_hz"])
            return
        assert commands[0].rPR == (10 if delayed else 191) and commands[0].rGTO == 1
        if case == "hammer_no_ack":
            assert len(receipts) > 1 and len(commands) == 2
            assert all(r["gripper_dispatch"] == "awaiting_echo" for r, _ in receipts[1:])
            assert 500_000_000 <= command_times[-1] - command_times[0] < 525_000_000
        if case.startswith("hammer_echo_") or case == "hammer_stale_echo":
            assert len(receipts) == 1 and command_times[-1] - command_times[0] < 500_000_000
        assert (commands[0].rSP, commands[0].rFR) == (20, 5)
        if reason == "task_step_limit":
            if delayed:
                assert [c.rPR for c in commands] == [10, 191]
                assert rows[0]["dynamic_timing"]["pre_echo_skips"] == int(direct)
                assert len(receipts) == 2
                assert receipts[1][0]["submission_tcp_world_m"][2] == pytest.approx(
                    .149 - .08 + .02 * (229 - 10) / 226)
                assert 200_000_000 <= receipts[1][1] - receipts[0][1] < 250_000_000
                assert 125_000_000 <= switches[0] - receipts[1][1] < 150_000_000
                final = rows[0]["final_gripper"]
                assert final["elapsed_ms"] >= 200
                assert dict(final["registers"]) == dict(gACT=1, gSTA=3, gFLT=0, gGTO=1,
                                                       gPR=191, gPO=116, gOBJ=2, gCU=0)
            elif case in ("hammer_pause_motion", "hammer_pause_pending"):
                assert [c.rGTO for c in commands] == [1, 0, 1]
            else:
                assert len(commands) == 1
            assert rows[0]["stop_confirmed"] and rows[0]["final_controller_state"] == "disarmed"
            assert results[-1].gripper_status == "closing_contact"
            if case == "hammer_horizon":
                assert len(receipts) == 2
                assert receipts[0][0]["submission_tcp_world_m"][2] == pytest.approx(.089)
                assert receipts[1][0]["submission_tcp_world_m"][2] == pytest.approx(.079)
        else:
            assert commands[-1].rGTO == 0
            assert rows[0]["final_controller_state"] == ("stopped" if case == "hammer_echo_cancel" else "fault")
    elif case in OBJECT_TASKS:
        assert len(receipts) == 2 and not commands
        assert rows[0]["policy_task"] == adapter.policy_task
        assert rows[0]["stop_confirmed"] and rows[0]["final_controller_state"] == "disarmed"
        assert rows[0]["accepted_action_count"] == 2
        assert "reach_lifecycle" not in rows[0]
    elif reason == "task_step_limit":
        for row in rows:
            life = row["reach_lifecycle"]
            assert row["stop_confirmed"] and row["final_controller_state"] == "disarmed"
            assert life["window_geometry"]["inside_radius"] and life["idle_geometry"]["inside_radius"]
            assert life["episode_outcome"] == "horizon" and life["task_success"] is None
            assert life["window_offset_ms"] == 0
            assert not life["finite_finalization_started"]
        if case == "zero":
            assert not switches and not robot.move.called
        else:
            assert switches[-1] - receipts[-1][1] == 125_000_000
    elif reason == "stop_requested":
        assert rows[0]["final_controller_state"] == "stopped"
    else:
        assert results[0].status == "failed" and rows[0]["final_controller_state"] == "fault"


@pytest.mark.parametrize("reason,outcome", [
    ("task_step_limit", "horizon"), ("stop_requested", "manual_stop"),
    ("controlled_stop_failed", "stop_unconfirmed"), ("motion_completion_timeout", "motion_timeout"),
    ("task_action_rejected", "action_rejected"), ("xyz_action_sender_disconnected", "sender_lost"),
])
def test_client_terminal_result(monkeypatch, tmp_path, reason, outcome):
    clock = Clock()
    monkeypatch.setattr(client, "time", clock)
    session = "a"*32
    initial = dict(session_id="reader", controller_state=dict(session_id=session, sequence=5))
    policy = dict(sample_ns=clock.ns, source="native_sac", action_ready_monotonic_ns=clock.ns, execution_mode="inference_only",
                  action_valid=True, observation_valid=True, task=hc.LAB_REACH_TASK, action=[0,0,0,1],
                  robot_state=dict(status="ok", controller_status="armed", controller_sequence=5,
                                   reader_session_id="reader", controller_session_id=session))
    monkeypatch.setattr(client, "fresh_controller_snapshot", lambda *a: initial)
    replies, results = deque(), deque()
    def publish(wire):
        req = hc.decode(wire)
        reply = dict(xyz_receipt=True, session_id=session, state_sequence=5,
                     accepted=True, task_steps_remaining=0)
        replies.append(json.dumps(dict(reply, request_id="other", accepted=False)))
        replies.append(json.dumps(dict(reply, request_id=req.request_id)))
        for sid, seq in [(session,4), ("c"*32,5)]:
            results.append(hc.encode(MotionResult(sid,seq,clock.time_ns(),"failed","old")))
        status = "stopped" if reason in ("task_step_limit","stop_requested") else "failed"
        results.append(hc.encode(MotionResult(session,5,clock.time_ns(),status,reason)))
    from panda_deployment.experiment_log import log_execution
    frames = tmp_path / "frames.jsonl"
    frames.touch()
    response = log_execution(frames, lambda record: client.send_task_actions(
        FakeRos(), NS(publish=publish), [], replies, results, None, initial, rows=iter([policy]), record=record))
    sent, receipt, terminal = map(json.loads, (tmp_path / "execution.jsonl").read_text().splitlines())
    assert sent["event"] == "sent" and receipt["event"] == "receipt" and terminal["event"] == "result"
    assert receipt["data"]["request_id"] == sent["data"]["request_id"]
    assert receipt["data"]["accepted"] and terminal["data"] == response
    assert response["motion_result"]["reason"] == reason
    assert response["episode_outcome"] == outcome and response["task_success"] is None
    assert response["task_steps_remaining"] == 0


def test_preview_ignores_grants_but_accepts_stop(monkeypatch):
    clock = Clock()
    monkeypatch.setattr(hc.ipc, "time", clock)
    channel = Mock()
    packet = hc.ipc.grant_message("current", clock.ns, [200, 20, 5])
    channel.recvfrom.side_effect = [(packet, None), BlockingIOError(), (b"stop", None)]
    stop = threading.Event()
    assert hc.ipc.poll_xyz_access(channel, None, stop) is None
    assert not stop.is_set()
    assert hc.ipc.poll_xyz_access(channel, None, stop) is None
    assert stop.is_set()


def test_start_joint_limit_does_not_change_pause_or_stop_limit():
    ctrl = hc.Controller(Mock(), Mock(), fm.Limits.lab_reach(), Mock(), mode=hc.ExecutionMode.TASK)
    ctrl.raw = NS(O_ddP_EE_c=[0.]*6)
    twist = NS(linear_m_s=(0.,)*3, angular_rad_s=(0.,)*3)
    for speed, expected in [(.1, False), (-.1, False), (.1, True), (.100001, False),
                            (0., False), (0., False), (.1, True)]:
        ctrl.sample = NS(commanded_cartesian_velocity_base=twist, joint_velocities_rad_s=[speed]+[0.]*6)
        ctrl._record_rest()
        assert ctrl._rest_confirmed() is expected
    ctrl.pause_started = 1
    ctrl._record_rest()
    assert not ctrl._rest_confirmed()
    assert fm.stationary_issue([.0068]+[0.]*6) is not None


@pytest.mark.parametrize("delay_ms", [102, 125, 204, 306, 408, 499, 500, 501])
def test_dynamic_echo_deadline_and_timing_log(delay_ms):
    sent = 1_000_000_000
    echo = gripper.TargetEcho(10, sent)
    events = []
    def event(level, name, **details):
        events.append((name, details))

    def observe(delay, target, goto=1, poll_lag=0):
        stamp = sent + delay * 1_000_000
        sample = dict(host_observed_monotonic_ns=stamp,
                      registers=dict(gGTO=goto, gPR=target, gPO=3, gOBJ=0))
        return echo.observe(sample, stamp + poll_lag, sent + 125_000_000, event)

    assert observe(0, 10) is None  # pre-existing same value is not a new echo
    assert observe(50, 10, goto=0) is None
    assert observe(100, 0) is None
    assert echo.ack_ns is None
    assert echo.hold_reason(sent) == "awaiting_echo"
    if delay_ms > 125:
        assert observe(125, 0) is None
        assert events[-1][0] == "robotiq_waiting_for_echo"
    result = observe(delay_ms, 10, poll_lag=2_000_000)
    if delay_ms > 500:
        assert result == "robotiq_target_not_acknowledged"
        assert echo.ack_ns is None and events[-1][0] == "robotiq_ack_timeout"
        return
    assert result is None and events[-1][0] == "robotiq_ack"
    assert echo.delayed == (delay_ms > 125)
    assert echo.hold_reason(echo.ack_ns - 1) == ("pre_echo_state" if echo.delayed else None)
    assert echo.hold_reason(echo.ack_ns) is None
    assert events[-1][1]["ack_ms"] == delay_ms
    assert events[-1][1]["gPO"] == 3  # command echo does not imply arrival
    assert observe(delay_ms + 102, 10) is None
    assert observe(delay_ms + 204, 0) == "robotiq_target_not_acknowledged"
    assert events[-1][0] == "robotiq_echo_lost"


@pytest.mark.parametrize("event", ["settled", "contact", "reflex", "construction", "timeout"])
def test_supervised_final_brake(rig, monkeypatch, event):
    clock = Clock()
    monkeypatch.setattr(fm, "time", clock)
    robot = rig.robot
    robot.poll_motion.return_value = False
    if event == "construction":
        rig.sdk.FinalBrake.side_effect = ValueError("invalid limits")

    def join(*, timeout):
        if robot.stop.called:
            return True
        assert timeout == fm.POLL_S
        clock.sleep(timeout)
        if event == "reflex":
            raise RuntimeError("reflex")
        return event == "settled" and clock.ns - start >= 440_000_000

    robot.join_motion.side_effect = join
    guard = Mock(side_effect=RuntimeError("contact") if event == "contact" else None)
    start = clock.ns
    joined, error = fm.stop_motion(robot, Mock(), sdk=rig.sdk, smooth=True, attempts=1,
                                   fail_on_smooth_timeout=True, final_brake=rig.sdk.FinalBrake,
                                   supervise=guard)
    assert joined
    assert (error is None) == (event == "settled")
    assert robot.stop.called == (event in ("contact", "construction", "timeout"))
    assert guard.call_count == dict(settled=21, contact=1, reflex=0, construction=0, timeout=100)[event]
    rig.sdk.CartesianPoseStopMotion.assert_not_called()
    if event == "timeout":
        assert isinstance(error, TimeoutError)


def test_task_sender_polls_empty_log_without_spending_publish_budget(tmp_path, monkeypatch):
    clock = Clock()
    monkeypatch.setattr(client, "time", clock)
    initial = dict(session_id="reader", controller_state=dict(session_id="session", sequence=10))
    monkeypatch.setattr(client, "fresh_controller_snapshot", lambda *a: initial)
    path = tmp_path / "frames.jsonl"
    path.touch()
    rows = client.live_policy_rows(path, latest=True)
    results, published, records = deque(), [], []
    start = clock.ns
    # Ready just after polling, two updates within the publish limit, then a stale sample.
    updates = deque([(1, 1), (12, 2), (25, 3), (110, 4), (131, 5)])

    def sleep(seconds):
        Clock.sleep(clock, seconds)
        while updates and clock.ns >= start + updates[0][0]*10**6:
            ms, seq = updates.popleft()
            ready = start + ms*10**6
            row = dict(sample_ns=ready - (250_000_000 if seq == 4 else 0), source="native_sac",
                       action_ready_monotonic_ns=ready, execution_mode="inference_only",
                       action_valid=True, observation_valid=True, task=hc.LAB_REACH_TASK,
                       action=[0,0,0,1], robot_state=dict(status="ok", controller_status="moving",
                       controller_sequence=seq, reader_session_id="reader", controller_session_id="session"))
            with path.open("a") as log:
                print(json.dumps(dict(policy=row)), file=log)

    def publish(wire):
        req = hc.decode(wire)
        published.append((req.state_sequence, clock.ns))
        if req.state_sequence == 5:
            results.append(hc.encode(MotionResult("session", 5, clock.time_ns(), "stopped", "task_step_limit")))

    clock.sleep = sleep
    first = dict(session_id="reader", controller_state=dict(session_id="session", sequence=1))
    client.send_task_actions(FakeRos(), NS(publish=publish), [], deque(), results, None, first,
                             rows=rows, record=lambda event, data: records.append(data))
    assert [seq for seq, _ in published] == [1, 3, 5]
    assert all(b[1] - a[1] >= client.PERIOD_NS for a, b in zip(published, published[1:]))
    assert [row["published_monotonic_ns"] for row in records] == [stamp for _, stamp in published]
    assert max(records[i]["ready_to_publish_ms"] for i in (0, 2)) <= 2


def test_task_gripper_repeated_target_and_stop_across_grants(monkeypatch):
    monkeypatch.setattr(gripper, "time", Clock())
    publisher = Mock()
    publisher.get_num_connections.return_value = 1
    controller = Mock(gripper_sample={
        "host_observed_monotonic_ns": gripper.time.monotonic_ns(),
        "registers": {"gACT": 1, "gGTO": 1, "gPR": 0, "gPO": 3},
    })

    for _ in range(2):
        grip = gripper.TaskGripper(controller, publisher, NS, (80, 90), NS(remaining=2),
                                   dynamic=True, fixed=False, healthy=gripper.gripper_fresh, interrupted=lambda: False)
        for expected in ("sent", "unchanged"):
            reply = {"command_sequence": 1}
            grip.dispatch(100, reply, 1, None)
            assert reply["gripper_dispatch"] == expected
        assert grip.stop() == ("stop_requested", 3)
        assert grip.stop() == (None, None)

    assert [call.args[0].rGTO for call in publisher.publish.call_args_list] == [1, 0, 1, 0]
