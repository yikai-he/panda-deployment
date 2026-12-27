"""Offline only. Exercise the actual startup dispatch and Franky supervision."""
import math
from unittest.mock import Mock

import pytest

from helpers.cartesian import frame
from scripts import lab_task, panda_cartesian_home
from panda_deployment import cartesian_home as home
from panda_deployment.franky_motion import Limits
from panda_deployment.lab_tasks import DYNAMIC_TASKS, start_xyzw


@pytest.mark.parametrize("task", ["reach", *DYNAMIC_TASKS])
def test_quarantined_before_gripper(monkeypatch, task):
    launch = Mock()
    monkeypatch.setattr(lab_task.subprocess, "call", launch)
    with pytest.raises(SystemExit):
        lab_task.main("controller", ["--task", task, "--start", "--confirm-fci-and-collision-settings"])
    launch.assert_not_called()


def test_no_joint_stop_trajectory():
    from panda_deployment.franky_motion import stop_motion
    robot, sdk = Mock(), Mock()
    robot.join_motion.return_value = True
    assert stop_motion(robot, Mock(), sdk=sdk, smooth=True, joint=True) == (True, None)
    robot.stop.assert_called_once()
    robot.move.assert_not_called()
    sdk.JointPositionStopMotion.assert_not_called()


def wrist_frame(i, yaw, j7=.699, dx=0):
    q = [-.07, .003, -.017, -2.61, 0., 2.61, j7-yaw]
    r = frame(i, yaw, dx, q=q, q_d=q[:], dq_d=[0.]*7)
    r.time.to_msec = lambda: 70*i
    return r


def run(rig, task, rows, confirm, monitor=lambda: None):
    it = iter(rows)
    type(rig.robot).state = property(lambda _: next(it))
    for name in ("JointPositionStopMotion", "JointState", "JointWaypoint", "JointWaypointMotion"):
        setattr(rig.sdk, name, Mock())
    home.run_home(rig.sdk, rig.robot, Limits.lab_task(task), home.LAB_TASK_START,
                  lambda event, **kw: rig.events.append(event), startup_confirm=confirm, monitor=monitor)


@pytest.mark.parametrize("task,source,target", [
    ("button", 0., math.pi/2), ("hammer", math.pi/2, -math.pi/4),
    ("reach", -math.pi/4, 0.), ("push_cuboid", math.pi/2, 0.)])
def test_transfer(rig, task, source, target):
    with pytest.raises(RuntimeError, match="quarantined"):
        run(rig, task, [wrist_frame(i,source) for i in range(3)], lambda _:True)
    rig.robot.move.assert_not_called()


@pytest.mark.parametrize("task", ["reach", *DYNAMIC_TASKS])
def test_already_home(rig, task):
    q = start_xyzw(task)
    confirm = Mock()
    run(rig, task, [frame(i, 2*math.atan2(q[2], q[3])) for i in range(3)], confirm)
    assert rig.events[-1] == "already_home"
    confirm.assert_not_called()
    rig.robot.move.assert_not_called()


@pytest.mark.parametrize("yaw,j7,dx,reason", [
    (.4,.699,0,"known stationary"), (0.,.699,.01,"known stationary"),
    (0.,-2.,0,"joint limits"), (0.,.699,0,"quarantined")])
def test_unsafe_or_cancelled(rig,yaw,j7,dx,reason):
    with pytest.raises(RuntimeError, match=reason):
        run(rig,"button",[wrist_frame(i,yaw,j7,dx) for i in range(3)],lambda _:False)
    rig.robot.move.assert_not_called()


def test_startup_requires_local_terminal(monkeypatch):
    monkeypatch.setattr(panda_cartesian_home.sys.stdin,"isatty",lambda:False)
    with pytest.raises(SystemExit):
        panda_cartesian_home.main(["--prepare-controller","--task","hammer","--confirm-fci-and-collision-settings"])


def test_guard_latches_feedback_loss(monkeypatch):
    from types import SimpleNamespace
    import sys
    import time
    from scripts import panda_gripper_init, panda_hardware_controller
    from panda_deployment import gripper

    ros = Mock()
    ros.is_shutdown.return_value = False
    sub = Mock()
    sub.get_num_connections.return_value = 1
    sample = dict(host_observed_monotonic_ns=time.monotonic_ns(),
                  registers=dict(gACT=1, gSTA=3, gFLT=0, gGTO=1, gOBJ=3, gPR=0, gPO=3))
    def subscribe(topic, cls, cb, **kw):
        sub.receive = cb
        cb(sample)
        return sub

    ros.Subscriber.side_effect = subscribe
    monkeypatch.setitem(sys.modules, "rospy", ros)
    monkeypatch.setitem(sys.modules, "robotiq_2f_gripper_control.msg",
                        SimpleNamespace(Robotiq2FGripper_robot_input=object))
    monkeypatch.setattr(panda_gripper_init, "stable_endpoint", lambda *_: ("open", 3))
    monkeypatch.setattr(panda_hardware_controller, "check_ros_transport", Mock())
    monkeypatch.setattr(gripper, "load_gripper_profile", Mock())
    monkeypatch.setattr(gripper, "gripper_feedback", lambda msg: msg)
    with pytest.raises(RuntimeError, match="lost task gripper"):
        with panda_cartesian_home.gripper_guard("button") as check:
            check()
            sub.receive(dict(sample, registers=dict(sample["registers"],gOBJ=2)))
            sub.receive(sample)
            check()
    sub.unregister.assert_called_once()


@pytest.mark.parametrize("field", ["O_T_EE_c", "O_T_EE"])
def test_invalid_pose_during_mock_joint_motion(rig, monkeypatch, field):
    from panda_deployment.franky_readonly import FrankyStateReadError
    # Only the test double can pass the quarantined wrist constructor.
    sentinel = object()
    monkeypatch.setattr(home.WristTransfer, "motion", lambda self, sdk: sentinel)
    rows = [wrist_frame(i, 0.) for i in range(9)]
    setattr(rows[6], field, [0.] * 16)
    rig.robot.poll_motion.side_effect = [True, True, False]
    error = ValueError if field == "O_T_EE_c" else FrankyStateReadError
    with pytest.raises(error) as caught:
        run(rig, "button", rows, lambda _: True)
    reason = caught.value if field == "O_T_EE_c" else caught.value.__cause__
    assert f"{field} bottom row=" in str(reason)
    rig.robot.move.assert_called_once_with(sentinel, asynchronous=True)
    rig.sdk.JointPositionStopMotion.assert_not_called()
    rig.robot.stop.assert_called_once()
    assert "stop_confirmed" in rig.events


@pytest.mark.parametrize("joint", range(6))
def test_off_axis_drift_during_mock_wrist_transfer(rig, monkeypatch, joint):
    sentinel = object()
    monkeypatch.setattr(home.WristTransfer, "motion", lambda self, sdk: sentinel)
    rows = [wrist_frame(i, 0.) for i in range(9)]
    rows[6].q[joint] += .01
    rows[6].q_d[joint] += .01
    rig.robot.poll_motion.side_effect = [True, True, False]
    with pytest.raises(RuntimeError, match="joint corridor"):
        run(rig, "button", rows, lambda _: True)
    rig.robot.move.assert_called_once_with(sentinel, asynchronous=True)
    rig.robot.stop.assert_called_once()
    rig.sdk.JointPositionStopMotion.assert_not_called()


def test_unconfirmed_joint_stop_preserves_original_error(rig, monkeypatch):
    sentinel = object()
    monkeypatch.setattr(home.WristTransfer, "motion", lambda self, sdk: sentinel)
    rows = [wrist_frame(i, 0.) for i in range(7)]
    rows[6].O_T_EE_c = [0.] * 16
    rig.robot.poll_motion.side_effect = [True, True, False]
    rig.robot.join_motion.return_value = False
    with pytest.raises(RuntimeError, match="STOP UNCONFIRMED.*O_T_EE_c"):
        run(rig, "button", rows, lambda _: True)
    rig.robot.move.assert_called_once_with(sentinel, asynchronous=True)
    rig.sdk.JointPositionStopMotion.assert_not_called()
    assert "stop_confirmed" not in rig.events
