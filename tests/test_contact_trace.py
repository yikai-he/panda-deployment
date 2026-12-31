import json
import math
from types import SimpleNamespace as NS

import pytest

from helpers.cartesian import frame
from panda_deployment.contact_trace import ContactTrace
from panda_deployment.controller import Controller
from panda_deployment.franky_motion import Limits
from scripts.panda_hardware_controller import load_lab_controller


def test_history_and_reflex_tail(tmp_path):
    adapter, limits = load_lab_controller("reach", None)
    diag = NS(session="test", policy=adapter.policy_task, start=10, open=True, accepted=37)
    ctrl = NS(diagnostics=diag, gripper_sample=None, limits=limits, status="fault",
              command=NS(sequence=91), submitted_target_ee_base_m=(0, 0, .15))
    trace = ContactTrace(tmp_path, adapter)
    trace.target = (.4, 0, .07)
    for i in range(515):
        ctrl.raw = frame(i, angle=math.pi/2)
        trace.capture(ctrl, i*20_000_000, i)
    trace.finish(ctrl, 514*20_000_000+1, "moving", "supervision", True, False)
    diag.open = False
    ctrl.raw = frame(515, current_errors=["cartesian_reflex"], O_F_ext_hat_K=[0, 1, -28, 0, 0, math.nan],
                     K_F_ext_hat_K=[1,1,-31,1,1,1], tau_ext_hat_filtered=[-2]*7, cartesian_collision=[0,0,1,0,0,0])
    c, s = math.cos(.1), math.sin(.1)
    ctrl.raw.O_T_EE[:12] = [c,0,-s,0, 0,1,0,0, s,0,c,0]
    trace.capture(ctrl, 515*20_000_000, 515)
    ctrl.raw = frame(516, O_T_EE=[], joint_contact=[1]*7)
    trace.capture(ctrl, 516*20_000_000, 516)
    trace.close()
    report = json.loads(next(tmp_path.glob("contact_*.json")).read_text())
    assert "hammer_shadow" not in report
    rows = report["samples"]
    assert "(post-summary)" in report["threshold_report"]
    assert report["summary_index"] == 512 and len(rows) == 514
    assert rows[0]["robot_ms"] == 60 and report["max_host_gap_ms"] == 20
    assert rows[0]["tilt_deg"] == 0 and rows[0]["command_sequence"] == 91
    assert rows[0]["tcp_z_error_mm"] == pytest.approx((rows[0]["tcp_base_m"][2]-.07)*1000)
    assert rows[-3]["relative_ms"] < 0 < rows[-2]["relative_ms"]
    assert rows[-2]["tilt_deg"] == pytest.approx(math.degrees(.1))
    assert rows[-2]["ee_z_axis_base"][0] == pytest.approx(s)
    assert rows[-2]["current_errors"] == ["cartesian_reflex"]
    assert rows[-2]["O_F_ext_hat_K"][2] == -28
    assert report["peak_abs"]["O_F_ext_hat_K"] == [0,1,28,0,0,None]
    assert report["peak_abs"]["tau_ext_hat_filtered"] == [2]*7
    assert rows[-1]["ee_xyzw"] is None and rows[-1]["joint_contact"] == [1]*7


def test_trace_failure_does_not_change_read():
    from unittest.mock import Mock

    raw = frame(1)
    ctrl = Controller(None, NS(state=raw), Limits.lab_reach(), None)
    ctrl.log = Mock()  # Independent of the ROS logger propagation settings.
    ctrl.contact_trace = NS()
    assert ctrl._read_native() is raw
    assert ctrl.contact_trace is None
    ctrl.log.exception.assert_called_once_with("Contact trace disabled")


def test_hammer_shadow_warns_once_and_never_issues_commands(tmp_path):
    import time
    from unittest.mock import Mock

    adapter, limits = load_lab_controller("hammer", None)
    robot = NS(move=Mock(), stop=Mock())
    ctrl = Controller(None, robot, limits, Mock())
    diag = ctrl.diagnostics
    diag.event = Mock()
    trace = ctrl.contact_trace = ContactTrace(tmp_path, adapter)
    ctrl.status = "moving"
    ctrl.command = NS(sequence=966)
    ctrl.submitted_target_ee_base_m = (.43, -.04, .11)
    try:
        for episode in (1, 2):
            diag.begin("test", episode, "action-task", adapter.policy_task, 200, (.43, -.04, .149))
            diag.accepted = 38
            trace.target = (.43, -.04, .04)
            for i in range(7):
                ctrl.gripper_sample = dict(host_observed_monotonic_ns=time.monotonic_ns(),
                                           registers=dict(gPR=226, gPO=128, gOBJ=2))
                robot.state = frame(i+episode*10, robot_mode=NS(name="Move"),
                                    O_F_ext_hat_K=[0,0,-12 if episode == 1 else 0,0,0,0],
                                    current_errors=["cartesian_reflex"] if episode == 1 and i == 6 else [])
                ctrl.read()
                assert not ctrl.read_failed and ctrl.status == "moving"
            trace.finish(ctrl, time.monotonic_ns(), "moving", "test", False, None)
            diag.open = False
    finally:
        trace.close()
    robot.move.assert_not_called()
    robot.stop.assert_not_called()
    ctrl.publish_result.assert_not_called()
    warnings = [call for call in diag.event.call_args_list if call.args[1] == "hammer_descent_shadow"]
    assert len(warnings) == 1 and warnings[0].args[0] == "WARNING"
    report = json.loads((tmp_path / "contact_test_1.json").read_text())
    shadow = report["hammer_shadow"]
    hit = shadow["first_warning"]
    assert hit["command_sequence"] == 966 and hit["accepted_steps"] == 38
    assert hit["fz_n"] == -12 and hit["vz_mm_s"] == 0
    assert hit["gap_mm"] == pytest.approx(report["samples"][3]["tcp_z_error_mm"])
    assert shadow["reflex_observed"] and shadow["device_lead_ms"] == 60
    assert shadow["host_lead_ms"] > 0
    later = json.loads((tmp_path / "contact_test_2.json").read_text())["hammer_shadow"]
    assert later["first_warning"] is None and not later["reflex_observed"]
    assert later["device_lead_ms"] is None


def test_fault_report_relay(tmp_path, capsys):
    from collections import deque
    from panda_deployment.experiment_log import matching_report, print_summary

    adapter, limits = load_lab_controller("hammer", None)
    diag = NS(session="test", policy=adapter.policy_task, start=10, open=True, accepted=37,
              failure=("motion_supervision_failed", "controller error"),
              gripper_events=[dict(event="robotiq_ack_timeout", elapsed_ms=501, rPR=133, gPR=10)])
    ctrl = NS(diagnostics=diag, gripper_sample=None, limits=limits, status="fault",
              start=NS(ee_quaternion_base_xyzw=(0, 0, 0, 1)), command=NS(sequence=91),
              submitted_target_ee_base_m=None)
    motion = dict(session_id="test", timestamp_ns=987, command_sequence=91, status="failed")
    messages = deque()
    trace = ContactTrace(tmp_path, adapter)
    trace.publish_report = messages.append
    trace.failed_result = NS(**motion)
    for i in range(2):
        ctrl.raw = frame(i, angle=.1, dx=.4*i, O_T_EE_c=frame(0).O_T_EE,
                         K_F_ext_hat_K=[0, 0, -30.12, 0, 0, 0],
                         tau_ext_hat_filtered=[0]*6+[-21], current_errors=["cartesian_reflex"])
        trace.capture(ctrl, i*20_000_000, i)
    trace.finish(ctrl, 20_000_001, "moving", "motion_supervision_failed", True, False)
    trace.close()
    report = matching_report(messages, motion, timeout=0)
    assert report in capsys.readouterr().out
    assert "cartesian_reflex" in report and "EXCEEDED by 0.12 N" in report
    assert "Force O Z           unavailable" in report
    assert "robotiq_ack_timeout" in report and "501 ms" in report
    for label in ("Joint J7", "EE speed", "EE tracking", "EE rotation"):
        assert any(line.startswith(label) and "EXCEEDED" in line for line in report.splitlines())
    assert "EE workspace  X" in report and "TCP workspace  unavailable" in report
    assert "Stop confirmed  False" in report
    saved = json.loads(next(tmp_path.glob("contact_*.json")).read_text())
    assert saved["threshold_report"] in report
    print_summary(tmp_path, {"motion_result": motion}, report)
    assert report in (tmp_path / "summary.txt").read_text()


def test_no_stale_or_unmatched_report():
    from collections import deque
    from panda_deployment.experiment_log import matching_report

    motion = dict(session_id="A", timestamp_ns=987, command_sequence=91, status="failed")
    messages = deque(["invalid", "{}"] + [
        json.dumps(dict(motion, report="old", **{k: v}))
        for k, v in (("session_id", "B"), ("timestamp_ns", 986), ("command_sequence", 90))])
    assert matching_report(messages, motion, timeout=0) is None
    assert matching_report(deque([json.dumps(dict(motion, report="old"))]),
                           dict(motion, status="stopped"), timeout=0) is None


def test_contact_peaks_preserve_missing_axes_and_zeroes():
    from panda_deployment.contact_trace import VECTORS, _peak_abs

    empty = {key: [None] * size for key, size in VECTORS.items()}
    assert _peak_abs([]) == empty
    blank = dict.fromkeys(VECTORS)
    a = dict(blank, O_F_ext_hat_K=[0., -3., None, 1., None, -2.])
    b = dict(blank, O_F_ext_hat_K=[None, 2., None, -4., 0., 3.])
    assert _peak_abs([blank, a, b]) == dict(empty, O_F_ext_hat_K=[0., 3., None, 4., 0., 3.])


def test_episode_falls_back_to_log_when_trace_directory_unwritable(tmp_path, monkeypatch):
    from unittest.mock import Mock
    from panda_deployment import contact_trace

    blocked = tmp_path / "file"
    blocked.write_text("not a directory")
    logger = Mock()
    monkeypatch.setattr(contact_trace, "LOG", logger)
    adapter, limits = load_lab_controller("reach", None)
    trace = ContactTrace(blocked, adapter)
    diag = NS(session="test", policy=adapter.policy_task, start=10)
    ctrl = NS(diagnostics=diag, status="disarmed", limits=limits)
    payload = json.dumps({"termination_reason": "task_step_limit"})
    trace.finish(ctrl, 20, "finalization", "task_step_limit", True, True, episode_json=payload)
    trace.close()
    logger.info.assert_called_once_with("Panda episode %s", payload)
