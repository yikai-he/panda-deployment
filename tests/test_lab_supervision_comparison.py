"""One-poll comparisons with synthetic states only. No SDK, ROS or motion commands."""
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
