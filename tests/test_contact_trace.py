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
                     K_F_ext_hat_K=[1]*6, tau_ext_hat_filtered=[-2]*7, cartesian_collision=[0,0,1,0,0,0])
    c, s = math.cos(.1), math.sin(.1)
    ctrl.raw.O_T_EE[:12] = [c,0,-s,0, 0,1,0,0, s,0,c,0]
    trace.capture(ctrl, 515*20_000_000, 515)
    ctrl.raw = frame(516, O_T_EE=[], joint_contact=[1]*7)
    trace.capture(ctrl, 516*20_000_000, 516)
    trace.close()
    report = json.loads(next(tmp_path.glob("contact_*.json")).read_text())
    rows = report["samples"]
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


def test_trace_failure_does_not_change_read(caplog):
    raw = frame(1)
    ctrl = Controller(None, NS(state=raw), Limits.lab_reach(), None)
    ctrl.contact_trace = NS()
    assert ctrl._read_native() is raw
    assert ctrl.contact_trace is None and "Contact trace disabled" in caplog.text
