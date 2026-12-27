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
@pytest.mark.parametrize("failure", [0, 1, 2])
def test_start_order(monkeypatch, task, failure):
    launch = Mock(side_effect=[9 if i == failure else 0 for i in range(1,4)])
    monkeypatch.setattr(lab_task.subprocess, "call", launch)
    result = lab_task.main("controller", ["--task", task, "--start", "--confirm-fci-and-collision-settings"])
    assert result == (9 if failure else 0)
    calls = [c.args[0] for c in launch.call_args_list]
    assert len(calls) == (failure or 3)
    assert calls[0][-2:] == ["--prepare-task", task]
    if failure != 1:
        assert calls[1][-4:] == ["--task", task, "--prepare-controller", "--confirm-fci-and-collision-settings"]
    if not failure:
        assert calls[-1][0] == "roslaunch"
    assert home.home_orientation(Limits.lab_task(task)) == start_xyzw(task)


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
    count = math.ceil(abs(target-source)/.0007)
    yaw = [source]*6 + [source+(target-source)*j/count for j in range(1,count+1)] + [target]*2
    rig.robot.poll_motion.side_effect = [True,True]+[False]*(count-1)+[True]
    confirm = Mock(return_value=True)
    run(rig, task, (wrist_frame(i, a) for i,a in enumerate(yaw)), confirm)
    confirm.assert_called_once_with("wrist")
    rig.robot.move.assert_called_once_with(rig.sdk.JointWaypointMotion.return_value, asynchronous=True)
    assert rig.sdk.JointState.call_args.args[0][-1,0] == pytest.approx(.699-target)
    assert rig.events == ["start_state", "wrist_preview", "completed"]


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
    (0.,-2.,0,"joint limits"), (0.,.699,0,"cancelled")])
def test_unsafe_or_cancelled(rig,yaw,j7,dx,reason):
    with pytest.raises(RuntimeError, match=reason):
        run(rig,"button",[wrist_frame(i,yaw,j7,dx) for i in range(3)],lambda _:False)
    rig.robot.move.assert_not_called()


@pytest.mark.parametrize("fault", ["contact","feedback","drift","speed","stale","joint"])
def test_wrist_fault_stops(rig,monkeypatch,fault):
    rows = [wrist_frame(i,0.) for i in range(7)]
    r = rows[-1]
    if fault == "contact":
        r.joint_contact[0] = 1
    elif fault == "drift":
        r.O_T_EE[12] += .004
    elif fault == "speed":
        r.dq_d[-1] = .02
    elif fault == "stale":
        r.time = rows[-2].time
    elif fault == "joint":
        r.q[1] += .01
    def monitor():
        if fault == "feedback" and rig.robot.move.called:
            raise RuntimeError("feedback lost")
    stop = Mock()
    monkeypatch.setattr(home,"confirm_home_stop",stop)
    with pytest.raises(RuntimeError):
        run(rig,"button",rows,lambda _:True,monitor)
    stop.assert_called_once()
    assert stop.call_args.kwargs["joint"]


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
