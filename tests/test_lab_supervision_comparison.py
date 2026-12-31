"""One-poll comparisons with synthetic states only. No SDK, ROS or motion commands."""
import json
import math
import time
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from helpers.cartesian import frame
from panda_deployment.controller import Controller, ExecutionMode
from panda_deployment.franky_motion import Limits, check_reach_target, commanded_pose
from panda_deployment.franky_readonly import CartesianVelocity
from panda_deployment.lab_tasks import HOME_TASKS, LAB_POLICY_IDS, start_xyzw


def synthetic_poll(task, case):
    yaw = 2 * math.atan2(start_xyzw(task)[2], start_xyzw(task)[3])
    robot = SimpleNamespace(state=frame(0, angle=yaw), poll_motion=Mock(return_value=False))
    ctrl = Controller(None, robot, Limits.lab_task(task), None, mode=ExecutionMode.TASK)
    ctrl.stop = Mock()
    ctrl.start = ctrl.reader.read_state()
    robot.state = frame(1, angle=yaw + (math.radians(3.1) if case == "rotation" else 0))
    if case == "tracking":
        robot.state.O_T_EE_c = frame(1, angle=yaw, dx=.046).O_T_EE
    ctrl.sample = ctrl.reader.read_state()
    if case == "speed":
        ctrl.sample = replace(ctrl.sample, estimated_cartesian_velocity_base=CartesianVelocity(
            (.081, 0, 0), (0, 0, 0)))
    x, y, z = ctrl.sample.ee_position_base_m
    ctrl.command = SimpleNamespace(target_ee_position_base_m=(x + (.046 if case == "target" else 0), y, z))
    ctrl.arm_position = (x - .046, y, z)
    ctrl.status = "armed" if case == "drift" else "moving"
    ctrl.arm_until_ns = time.monotonic_ns() + 10**9
    ctrl.diagnostics.begin("test", 0, ctrl.mode.value, LAB_POLICY_IDS[task], 200, ctrl.arm_position)
    return ctrl


WARNINGS = [
    ("speed", "speed_over_limit_m_s", .081),
    ("tracking", "tracking_over_limit_m", .046),
    ("target", "target_over_limit_m", .046),
    ("rotation", "rotation_over_limit_deg", 3.1),
    ("drift", "origin_drift_m", .046),
]


@pytest.mark.parametrize("task", HOME_TASKS)
@pytest.mark.parametrize("case,code,value", WARNINGS)
def test_lab_overruns_warn_without_stopping(task, case, code, value):
    ctrl = synthetic_poll(task, case)
    ctrl.diagnostics.events = Mock()
    ctrl.supervise()
    ctrl.stop.assert_not_called()
    assert ctrl.diagnostics.failure is None
    assert ctrl.status == ("armed" if case == "drift" else "moving")
    warning, = [c.args[0] for c in ctrl.diagnostics.events.send.call_args_list
                if c.args[0].get("warning_code") == code]
    assert warning["severity"] == ("INFO" if case == "target" else "WARNING")
    assert warning["value"] == pytest.approx(value)
    assert warning["value"] > warning["threshold"]
    if case == "tracking":
        check_reach_target(ctrl.sample.ee_position_base_m, commanded_pose(ctrl.raw)[0],
                           ctrl.command.target_ee_position_base_m, ctrl.limits)


@pytest.mark.parametrize("task", HOME_TASKS)
def test_contacts_warn_and_recover(task):
    ctrl = synthetic_poll(task, "normal")
    ctrl.raw.cartesian_contact[2] = 2
    ctrl.raw.joint_contact[6] = 1
    ctrl.supervise()
    stats = ctrl.diagnostics.warnings.stats
    assert stats["cartesian_contact"]["axes"] == [3]
    assert stats["joint_contact"]["axes"] == [7]
    ctrl.raw.cartesian_contact[2] = ctrl.raw.joint_contact[6] = 0
    ctrl.supervise()
    assert stats["cartesian_contact"]["recovered"] and stats["joint_contact"]["recovered"]
    ctrl.stop.assert_not_called()


@pytest.mark.parametrize("fault,detail", [
    ("outside", "outside the approved workspace"), ("error", "cartesian_reflex"),
    ("cartesian_collision", "cartesian_collision"), ("joint_collision", "joint_collision"),
    ("missing", "joint_contact"),
])
def test_interlocks_take_priority_over_contact_and_speed(fault, detail):
    ctrl = synthetic_poll("hammer", "speed")
    ctrl.raw.cartesian_contact[2] = 1
    if fault == "outside":
        ctrl.sample = replace(ctrl.sample, ee_position_base_m=(1., 0., .15))
    elif fault == "error":
        ctrl.sample = replace(ctrl.sample, current_errors=("cartesian_reflex",))
    elif fault == "missing":
        ctrl.raw.joint_contact = None
    else:
        getattr(ctrl.raw, fault)[0] = 1
    ctrl.supervise()
    ctrl.stop.assert_called_once_with("motion_supervision_failed")
    assert detail in ctrl.diagnostics.failure[1]


@pytest.mark.parametrize("case,code,value", WARNINGS[:-1])
def test_final_brake_records_overruns(case, code, value):
    ctrl = synthetic_poll("hammer", case)
    ctrl.reader = SimpleNamespace(read_state=lambda: ctrl.sample)
    assert ctrl._brake_sample(ctrl.start) is ctrl.sample
    assert ctrl.diagnostics.warnings.stats[code]["maximum_value"] == pytest.approx(value)


@pytest.mark.parametrize("task", HOME_TASKS)
def test_advisories_do_not_interrupt_lab_stream(task):
    ctrl = synthetic_poll(task, "normal")
    yaw = 2 * math.atan2(start_xyzw(task)[2], start_xyzw(task)[3])
    ctrl.robot.state = frame(2, angle=yaw, dx=.001, O_T_EE_c=frame(2, angle=yaw, dx=.038).O_T_EE)
    x, y, z = ctrl.start.ee_position_base_m
    ctrl.command.target_ee_position_base_m = (x + .039, y, z)
    ctrl.read()
    ctrl.supervise()
    ctrl.stop.assert_not_called()
    assert ctrl.diagnostics.failure is None
    assert ctrl.diagnostics.is_reach == (task == "reach")
    stats = ctrl.diagnostics.warnings.stats
    assert stats["measured_ee_speed_m_s"]["maximum_value"] == pytest.approx(.05)
    assert stats["tracking_near_limit_m"]["maximum_value"] == pytest.approx(.037)
    assert stats["target_near_limit_m"]["maximum_value"] == pytest.approx(.038)
    ctrl.log = Mock()
    ctrl._summary("moving", "stop_requested")
    summary = json.loads(ctrl.log.log.call_args.args[2])
    assert summary["warning_summary"] == stats
    assert ("reach_lifecycle" in summary) == (task == "reach")


def test_diagnostic_failures_leave_valid_measurement_and_stop_checks_intact():
    ctrl = synthetic_poll("hammer", "normal")
    warnings = ctrl.diagnostics.warnings
    warnings.speed = Mock(side_effect=RuntimeError("speed telemetry unavailable"))
    warnings.motion = Mock(side_effect=RuntimeError("motion telemetry unavailable"))
    ctrl.robot.state = frame(2, angle=0)
    ctrl.read()
    ctrl.supervise()
    ctrl.stop.assert_not_called()
    assert ctrl.diagnostics.diagnostic_errors == 2
    assert ctrl.measurement is not None and not ctrl.read_failed
    ctrl.raw.cartesian_collision[2] = 1
    ctrl.supervise()
    ctrl.stop.assert_called_once_with("motion_supervision_failed")
    assert "cartesian_collision" in ctrl.diagnostics.failure[1]


def test_gripper_wait_requires_stationary_arm_before_tracking_check():
    ctrl = synthetic_poll("hammer", "tracking")
    ctrl.reader = SimpleNamespace(read_state=lambda: ctrl.sample)
    ctrl._brake_sample(ctrl.start, waiting_for_gripper=True)
    assert "tracking_over_limit_m" in ctrl.diagnostics.warnings.stats
    ctrl.sample = replace(ctrl.sample, robot_mode="Move")
    with pytest.raises(RuntimeError, match="arm lost stationary confirmation during final gripper wait"):
        ctrl._brake_sample(ctrl.start, waiting_for_gripper=True)

def test_lab_stream_has_no_wall_clock_deadline(monkeypatch):
    from panda_deployment import controller
    from panda_deployment.diagnostics import configuration_summary

    ctrl = synthetic_poll("hammer", "normal")
    assert configuration_summary(ctrl.limits, "action-task")["motion_timeout_s"] is None
    clock = time.monotonic_ns()
    monkeypatch.setattr(controller, "time", SimpleNamespace(monotonic_ns=lambda: clock + 121_000_000_000))
    ctrl.supervise()
    ctrl.stop.assert_not_called()
    ctrl.robot.poll_motion.assert_called_once()


@pytest.mark.parametrize("task", HOME_TASKS)
def test_supervision_decodes_command_once_per_poll(task, monkeypatch):
    from panda_deployment import franky_motion

    ctrl = synthetic_poll(task, "normal")
    decode = Mock(wraps=franky_motion.reference_pose)
    monkeypatch.setattr(franky_motion, "reference_pose", decode)
    ctrl.supervise()
    ctrl.stop.assert_not_called()
    decode.assert_called_once_with(ctrl.raw, joint=False)

    # A previous validated pose must never mask invalid data on the next poll.
    ctrl.raw.O_T_EE_c = [0.] * 16
    ctrl.supervise()
    assert decode.call_count == 2
    ctrl.stop.assert_called_once_with("motion_supervision_failed")


@pytest.mark.parametrize("task", ["reach", "hammer"])
@pytest.mark.parametrize("sdk_failure", [False, True])
def test_final_stop_order_and_sdk_failure_with_new_idle_sample(monkeypatch, task, sdk_failure):
    ctrl = synthetic_poll(task, "normal")
    del ctrl.stop
    ctrl.command.sequence = 1
    ctrl.joined = False
    ctrl.publish_result = Mock()
    ctrl.log_termination = Mock()
    ctrl._summary = Mock()
    events = []
    idle = replace(ctrl.sample, robot_time_ms=ctrl.sample.robot_time_ms + 1,
                   robot_mode="Idle", joint_velocities_rad_s=(0.,) * 7)

    def interrupt(*args, **kwargs):
        events.append("join")
        return True, RuntimeError("SDK error") if sdk_failure else None

    monkeypatch.setattr("panda_deployment.controller.stop_motion", interrupt)
    ctrl.stop_gripper = lambda: events.append("grip") or ("at_target", 3)
    ctrl._brake_sample = lambda previous: events.append("sample") or idle
    ctrl.stop(window_check=lambda: events.append("check"))

    expected = ["join", "sample"]
    if not sdk_failure:
        expected.append("check")
    assert events == (expected + ["grip"] if task == "hammer" else ["grip"] + expected)
    ctrl.publish_result.assert_called_once()
    result = ctrl.publish_result.call_args.args[0]
    assert result.reason == ("controlled_stop_failed" if sdk_failure else "task_step_limit")
    assert result.status == ("failed" if sdk_failure else "stopped")
    assert ctrl.status == ("fault" if sdk_failure else "disarmed")
    assert ctrl._summary.call_args.kwargs["confirmed"] is (not sdk_failure)
    assert ctrl.sample is (None if sdk_failure else idle)
