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
    ctrl.arm_until_ns = ctrl.deadline_ns = time.monotonic_ns() + 10**9
    ctrl.diagnostics.begin("test", 0, ctrl.mode.value, LAB_POLICY_IDS[task], 200, ctrl.arm_position)
    return ctrl


@pytest.mark.parametrize("task", HOME_TASKS)
@pytest.mark.parametrize("case,field,comparison,detail", [
    ("speed", "measured_ee_speed_limit_m_s", .082, "estimated linear speed"),
    ("tracking", "tracking_error_limit_m", .047, "measured_to_commanded"),
    ("target", "target_error_limit_m", .047, "motion bounds"),
    ("rotation", "stream_orientation_limit_rad", math.radians(3.2), "orientation deviation"),
    ("drift", "initial_displacement_limit_m", .047, "authorized origin drift"),
])
def test_isolated_supervision_decision(task, case, field, comparison, detail):
    baseline = synthetic_poll(task, case)
    baseline.supervise(policy_task=LAB_POLICY_IDS[task])
    baseline.stop.assert_called_once()
    assert detail in baseline.diagnostics.failure[1]

    # Shift one comparison boundary only on a second fake controller. This models
    # the stop decision, not warning delivery or any subsequent physical trajectory.
    other = synthetic_poll(task, case)
    other.limits = replace(other.limits, **{field: comparison})
    other.supervise(policy_task=LAB_POLICY_IDS[task])
    other.stop.assert_not_called()
    assert other.diagnostics.failure is None
    if case == "tracking":
        # The next submission still uses the original admission check.
        with pytest.raises(ValueError, match="tracking_error_limit"):
            check_reach_target(other.sample.ee_position_base_m, commanded_pose(other.raw)[0],
                               other.command.target_ee_position_base_m, baseline.limits)


@pytest.mark.parametrize("fault,detail", [
    ("outside", "outside the approved workspace"), ("error", "cartesian_reflex"),
    ("contact", "cartesian_contact"), ("collision", "joint_collision"),
])
def test_independent_interlocks_during_speed_excursion(fault, detail):
    ctrl = synthetic_poll("hammer", "speed")
    ctrl.limits = replace(ctrl.limits, measured_ee_speed_limit_m_s=.082)
    if fault == "outside":
        ctrl.sample = replace(ctrl.sample, ee_position_base_m=(1., 0., .15))
    elif fault == "error":
        ctrl.sample = replace(ctrl.sample, current_errors=("cartesian_reflex",))
    elif fault == "contact":
        ctrl.raw.cartesian_contact[2] = 1
    else:
        ctrl.raw.joint_collision[0] = 1
    ctrl.supervise()
    ctrl.stop.assert_called_once_with("motion_supervision_failed")
    assert detail in ctrl.diagnostics.failure[1]


@pytest.mark.parametrize("case,detail", [
    ("speed", "estimated linear speed"), ("tracking", "tracking error during final stop"),
    ("target", "motion bounds"), ("rotation", "orientation deviation"),
])
def test_final_brake_rechecks_original_limits(case, detail):
    ctrl = synthetic_poll("hammer", case)
    ctrl.reader = SimpleNamespace(read_state=lambda: ctrl.sample)
    with pytest.raises((RuntimeError, ValueError), match=detail):
        ctrl._brake_sample(ctrl.start)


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
    with pytest.raises(RuntimeError, match="tracking error during final gripper wait"):
        ctrl._brake_sample(ctrl.start, waiting_for_gripper=True)
    ctrl.sample = replace(ctrl.sample, robot_mode="Move")
    with pytest.raises(RuntimeError, match="arm lost stationary confirmation during final gripper wait"):
        ctrl._brake_sample(ctrl.start, waiting_for_gripper=True)
