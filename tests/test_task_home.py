"""Offline only. Exercise the actual startup dispatch and Franky supervision."""
import math
import json
from pathlib import Path
from unittest.mock import Mock

import pytest

from helpers.cartesian import frame, waypoint_mock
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
    r.O_T_EE_d = r.O_T_EE.copy()
    r.time.to_msec = lambda: 70*i
    return r


def run(rig, task, rows, confirm, monitor=lambda: None, trace=None):
    it = iter(rows)
    type(rig.robot).state = property(lambda _: next(it))
    waypoint_mock(rig.sdk)
    home.run_home(rig.sdk, rig.robot, Limits.lab_task(task), home.LAB_TASK_START,
                  lambda event, **kw: rig.events.append(event), startup_confirm=confirm, monitor=monitor, trace=trace)


@pytest.mark.parametrize("task,source,target", [
    ("window_open", 0., math.pi/2), ("window_close", 0., math.pi/2), ("button", math.pi/2, 0.), ("hammer", math.pi/2, 0.),
    ("hammer", -math.pi/4, 0.),
    ("reach", -math.pi/4, 0.), ("push_cuboid", math.pi/2, 0.)])
def test_transfer(rig, task, source, target):
    # Cancel at preview. The absolute waypoint may be built but never submitted.
    confirm = Mock(return_value=False)
    with pytest.raises(RuntimeError, match="cancelled"):
        run(rig, task, [wrist_frame(i, source) for i in range(3)], confirm)
    confirm.assert_called_once_with("wrist")
    rig.sdk.JointWaypoint.assert_called_once_with(rig.sdk.JointState.return_value, rig.sdk.ReferenceType.Absolute)
    assert rig.sdk.JointState.call_args.args[0][-1, 0] == pytest.approx(.699 - target)
    rig.robot.move.assert_not_called()


@pytest.mark.parametrize("task", ["reach", *DYNAMIC_TASKS])
def test_already_home(rig, task):
    q = start_xyzw(task)
    confirm = Mock()
    run(rig, task, [frame(i, 2*math.atan2(q[2], q[3]), dq=[-.1]*7) for i in range(3)], confirm)
    assert rig.events[-1] == "already_home"
    confirm.assert_not_called()
    rig.robot.move.assert_not_called()


@pytest.mark.parametrize("yaw,j7,dx,reason", [
    (.4,.699,0,"cancelled"), (0.,.699,.01,"Home XYZ"),
    (0.,-2.,0,"joint limits"), (0.,.699,0,"cancelled")])
def test_unsafe_or_cancelled(rig,yaw,j7,dx,reason):
    with pytest.raises(RuntimeError, match=reason):
        run(rig,"window_close",[wrist_frame(i,yaw,j7,dx) for i in range(3)],lambda _:False)
    rig.robot.move.assert_not_called()


def test_startup_requires_local_terminal(monkeypatch):
    monkeypatch.setattr(panda_cartesian_home.sys.stdin,"isatty",lambda:False)
    with pytest.raises(SystemExit):
        panda_cartesian_home.main(["--prepare-controller","--task","hammer","--confirm-fci-and-collision-settings"])


@pytest.mark.parametrize("before_init", [True, False])
@pytest.mark.parametrize("task,zero,opened", [
    ("button", False, False), ("button", True, True), ("window_close", False, True), ("hammer", False, True)])
def test_guard_latches_feedback_loss(monkeypatch, task, zero, opened, before_init):
    if before_init:
        opened = not opened  # Keep the opposite endpoint until after Home.
    from types import SimpleNamespace
    import sys
    import time
    from scripts import panda_gripper_init
    from panda_deployment import lab_site
    from panda_deployment import gripper

    ros = Mock()
    ros.is_shutdown.return_value = False
    sub = Mock()
    sub.get_num_connections.return_value = 1
    sample = dict(host_observed_monotonic_ns=time.monotonic_ns(),
                  registers=dict(gACT=1, gSTA=3, gFLT=0, gGTO=1, gOBJ=3, gPR=0, gPO=3))
    if not opened:
        monkeypatch.setattr(gripper, "_closed_gpo", 228)
        sample["registers"].update(gPR=255, gPO=228)
    def subscribe(topic, cls, cb, **kw):
        sub.receive = cb
        cb(sample)
        return sub

    ros.Subscriber.side_effect = subscribe
    monkeypatch.setitem(sys.modules, "rospy", ros)
    monkeypatch.setitem(sys.modules, "robotiq_2f_gripper_control.msg",
                        SimpleNamespace(Robotiq2FGripper_robot_input=object))
    monkeypatch.setattr(panda_gripper_init, "stable_endpoint", lambda *_, **kw: ("open", 3) if opened else ("closed", 228))
    monkeypatch.setattr(lab_site, "check_ros_transport", Mock())
    monkeypatch.setattr(gripper, "load_gripper_profile", Mock())
    monkeypatch.setattr(gripper, "gripper_feedback", lambda msg: msg)
    with pytest.raises(RuntimeError, match="lost task gripper"):
        with panda_cartesian_home.gripper_guard(task, wrist_zero=zero, before_init=before_init) as check:
            check()
            sub.receive(dict(sample, registers=dict(sample["registers"],gOBJ=2)))
            sub.receive(sample)
            check()
    sub.unregister.assert_called_once()


@pytest.mark.parametrize("field", ["O_T_EE_d", "O_T_EE"])
def test_invalid_pose_during_mock_joint_motion(rig, monkeypatch, field):
    from panda_deployment.franky_readonly import FrankyStateReadError
    sentinel = object()
    monkeypatch.setattr(home.WristTransfer, "motion", lambda self, sdk: sentinel)
    rows = [wrist_frame(i, 0.) for i in range(10)]
    setattr(rows[6], field, [0.] * 16)
    rig.robot.poll_motion.side_effect = [True, True, False]
    error = ValueError if field == "O_T_EE_d" else FrankyStateReadError
    with pytest.raises(error) as caught:
        run(rig, "window_close", rows, lambda _: True)
    assert f"{field} bottom row=" in str(caught.value)
    rig.robot.move.assert_called_once_with(sentinel, asynchronous=True)
    rig.sdk.JointPositionStopMotion.assert_not_called()
    rig.robot.stop.assert_called_once()
    assert "stop_confirmed" in rig.events


@pytest.mark.parametrize("joint", range(6))
def test_off_axis_drift_during_mock_wrist_transfer(rig, monkeypatch, joint):
    sentinel = object()
    monkeypatch.setattr(home.WristTransfer, "motion", lambda self, sdk: sentinel)
    rows = [wrist_frame(i, 0.) for i in range(10)]
    rows[6].q[joint] += .01
    rows[6].q_d[joint] += .01
    rig.robot.poll_motion.side_effect = [True, True, False]
    with pytest.raises(RuntimeError, match="joint corridor"):
        run(rig, "window_close", rows, lambda _: True)
    rig.robot.move.assert_called_once_with(sentinel, asynchronous=True)
    rig.robot.stop.assert_called_once()
    rig.sdk.JointPositionStopMotion.assert_not_called()


def test_unconfirmed_joint_stop_preserves_original_error(rig, monkeypatch):
    sentinel = object()
    monkeypatch.setattr(home.WristTransfer, "motion", lambda self, sdk: sentinel)
    rows = [wrist_frame(i, 0.) for i in range(7)]
    rows[6].O_T_EE_d = [0.] * 16
    rig.robot.poll_motion.side_effect = [True, True, False]
    rig.robot.join_motion.return_value = False
    with pytest.raises(RuntimeError, match="STOP UNCONFIRMED.*O_T_EE_d"):
        run(rig, "window_close", rows, lambda _: True)
    rig.robot.move.assert_called_once_with(sentinel, asynchronous=True)
    rig.sdk.JointPositionStopMotion.assert_not_called()
    assert "stop_confirmed" not in rig.events


def mock_wrist_move(rig, monkeypatch, rows, task="window_close", polls=None, trace=None):
    sentinel = object()
    monkeypatch.setattr(home.WristTransfer, "motion", lambda self, sdk: sentinel)
    rig.robot.poll_motion.side_effect = polls or [True, True, False]
    try:
        run(rig, task, rows, lambda _: True, trace=trace)
    finally:
        rig.robot.move.assert_called_once_with(sentinel, asynchronous=True)
        rig.sdk.JointPositionStopMotion.assert_not_called()
        rig.sdk.CartesianPoseStopMotion.assert_not_called()


@pytest.mark.parametrize("joint", range(6))
@pytest.mark.parametrize("field", ["dq", "dq_d", "q", "q_d"])
def test_isolated_axis_violation(rig, monkeypatch, field, joint):
    rows = [wrist_frame(i, 0.) for i in range(10)]
    getattr(rows[6], field)[joint] += .501 if field == "dq" else .006
    with pytest.raises(RuntimeError, match=f"J{joint+1} "):
        mock_wrist_move(rig, monkeypatch, rows)
    rig.robot.stop.assert_called_once()
    assert "stop_confirmed" in rig.events


@pytest.mark.parametrize("fault", ["drift", "reflex", "collision", "contact", "sdk", "error", "repeated"])
def test_invalid_stop_feedback(rig, monkeypatch, fault):
    rows = [wrist_frame(i, 0.) for i in range(10)]
    rows[6].O_T_EE_d = [0.] * 16
    if fault == "drift":
        rows[8].q[5] -= .1
    elif fault == "reflex":
        rows[8].robot_mode.name = "Reflex"
    elif fault == "collision":
        rows[8].cartesian_collision[2] = 2
    elif fault == "contact":
        rows[8].joint_contact[0] = 1
    elif fault == "sdk":
        rig.robot.stop.side_effect = RuntimeError("stop failed")
    elif fault == "error":
        rows[8].current_errors = ["cartesian_reflex"]
    else:
        rows[8].time = rows[7].time
    with pytest.raises(RuntimeError, match="STOP UNCONFIRMED.*O_T_EE_d"):
        mock_wrist_move(rig, monkeypatch, rows)
    assert "stop_confirmed" not in rig.events


@pytest.mark.parametrize("source", ["reach", *DYNAMIC_TASKS])
@pytest.mark.parametrize("target", ["reach", *DYNAMIC_TASKS])
def test_task_pairs_offline(source, target):
    from panda_deployment.franky_readonly import FrankyReadOnlyBackend
    yaw = 2 * math.atan2(*start_xyzw(source)[2:])
    raw = wrist_frame(0, yaw)
    sample = FrankyReadOnlyBackend(lambda: raw).read_state()
    dest = start_xyzw(target)
    if start_xyzw(source) == dest:
        assert home.LAB_TASK_START.at_home(sample, home.HOME, dest, expected_xyzw=dest)
        return
    plan = home.WristTransfer.plan(sample, raw, home.HOME, start_xyzw(source), dest, home.LAB_TASK_START)
    assert plan.end[:6] == plan.start[:6]
    assert plan.end[6] == pytest.approx(.699 - 2*math.atan2(*dest[2:]))
    sdk = Mock()
    waypoint_mock(sdk)
    plan.motion(sdk)
    assert tuple(sdk.JointState.call_args.args[0][:, 0]) == plan.end
    sdk.JointPositionStopMotion.assert_not_called()


@pytest.mark.parametrize("source,target", [("reach","window_close"), ("window_close","hammer"), ("hammer","window_open")])
def test_full_synthetic_handoff(rig, monkeypatch, source, target):
    start = 2 * math.atan2(*start_xyzw(source)[2:])
    end = 2 * math.atan2(*start_xyzw(target)[2:])
    n = math.ceil(abs(end-start)*math.pi / (2*.014*.07))
    def rows():
        for i in range(6):
            yield wrist_frame(i, start)
        for i in range(1, n+1):
            u = math.pi*i/n
            r = wrist_frame(5+i, start+(end-start)*(1-math.cos(u))/2)
            r.robot_mode.name = "Move"
            r.dq[6] = r.dq_d[6] = -(end-start)*math.sin(u)*math.pi/(2*n*.07)
            r.O_T_EE_c = [0.]*16  # unused only during the simulated joint phase
            yield r
        # Idle and zero joint speeds alone must not end the handoff.
        yield wrist_frame(6+n, end, dx=.00014)
        yield wrist_frame(7+n, end)
        yield wrist_frame(8+n, end)
        settled.append(True)
        yield wrist_frame(9+n, end)
    settled = []
    trace = home.HomeTrace(target, home.LAB_TASK_START)
    mock_wrist_move(rig, monkeypatch, rows(), target, [True,True]+[False]*(n-1)+[True], trace)
    assert trace.rows[-1]["event"] == "completed" and not trace.dropped
    assert sum(r["event"] == "sample" for r in trace.rows) == n + 10
    assert rig.events[-1] == "completed"
    assert settled
    rig.robot.stop.assert_not_called()


def test_cartesian_handoff_requires_valid_command(rig, monkeypatch):
    rows = [wrist_frame(i, 0.) for i in range(11)]
    rows[7].O_T_EE_c = [0.]*16
    with pytest.raises(ValueError, match="O_T_EE_c"):
        mock_wrist_move(rig, monkeypatch, rows, polls=[True,True,True])
    assert "completed" not in rig.events
    rig.robot.stop.assert_not_called()  # worker already joined


def test_incident_joint_positions_rejected_even_with_zero_rates(rig, monkeypatch):
    rows = [wrist_frame(i, 0.) for i in range(10)]
    rows[6].q = [-.000047995, -.024515256, .000043619, -1.141375824,
                 -.002531663, .606956721, .000484794]
    rows[6].q_d = [-.000090434, -.025795760, .000054476, -1.139460763,
                   -.001917892, .606630526, .000447255]
    rows[7].robot_mode.name = "Reflex"
    rows[7].cartesian_collision[2] = 2
    with pytest.raises(RuntimeError, match="STOP UNCONFIRMED.*J1"):
        mock_wrist_move(rig, monkeypatch, rows)
    rig.robot.stop.assert_called_once()
    assert "stop_confirmed" not in rig.events


@pytest.mark.parametrize("dx,yaw", [(0.00014, 0.), (0., 0.0007)])
def test_wrist_needs_two_quiet_twists(rig, monkeypatch, dx, yaw):
    # Both samples say Idle with zero joint velocities. Measured EE still
    # moves on the second interval, well inside the Home pose tolerance.
    rows = [wrist_frame(i, 0.) for i in range(12)]
    rows[8] = wrist_frame(8, yaw, dx=dx)
    rows[6].O_T_EE_d = [0.] * 16
    consumed = []

    def readings():
        for i, row in enumerate(rows):
            consumed.append(i)
            yield row

    with pytest.raises(ValueError, match="O_T_EE_d"):
        mock_wrist_move(rig, monkeypatch, readings())
    assert "stop_confirmed" in rig.events
    assert consumed[-1] == 11


def test_wrist_preview_wraps_to_shortest_turn(rig):
    yaw = math.radians(-170)
    rows = [wrist_frame(i, yaw, j7=yaw) for i in range(3)]
    with pytest.raises(RuntimeError, match="cancelled"):
        run(rig, "window_close", rows, lambda _: False)
    # From -170 to +90 degrees, Base yaw decreases by 100 and J7 increases by 100.
    assert rig.sdk.JointState.call_args.args[0][-1, 0] == pytest.approx(math.radians(100))
    rig.robot.move.assert_not_called()


@pytest.mark.parametrize("tilt", [.0051, .02])
def test_wrist_rejects_tilt_at_home(rig, tilt):
    rows = [wrist_frame(i, 0.) for i in range(3)]
    c, s = math.cos(tilt), math.sin(tilt)
    for row in rows:
        row.O_T_EE[4:12] = [0, c, s, 0, 0, -s, c, 0]
    confirm = Mock(return_value=True)
    with pytest.raises(RuntimeError, match="vertical tool"):
        run(rig, "window_close", rows, confirm)
    confirm.assert_not_called()
    rig.robot.move.assert_not_called()


def test_wrist_rechecks_preview_after_confirmation(rig):
    rows = [wrist_frame(i, .4 if i < 3 else .401) for i in range(6)]
    with pytest.raises(RuntimeError, match="joint command changed"):
        run(rig, "window_close", rows, lambda _: True)
    rig.robot.move.assert_not_called()



def test_reviewed_connection_requires_pinned_sdk_and_matching_limits(monkeypatch):
    from panda_deployment import franky_motion as motion
    import sys
    sdk = Mock()
    install = Mock()
    monkeypatch.setattr("panda_deployment.franky_sdk.install_brake", install)
    monkeypatch.setitem(sys.modules, "franky", sdk)
    check = Mock(return_value={"matches_target_python_abi_and_versions": False})
    monkeypatch.setattr(motion, "check_sdk", check)
    limits = Limits.lab_task("window_close")
    with pytest.raises(RuntimeError, match="quarantined"):
        motion.open_robot(limits, "mock", reviewed_task="reach")
    check.assert_not_called()
    with pytest.raises(RuntimeError, match="SDK mismatch"):
        motion.open_robot(limits, "mock", reviewed_task="window_close")
    sdk.Robot.assert_not_called()
    check.return_value["matches_target_python_abi_and_versions"] = True
    motion.open_robot(limits, "mock", reviewed_task="window_close")
    install.assert_called_once_with(sdk, limits)
    sdk.Robot.assert_called_once_with("mock", default_torque_threshold=limits.torque_threshold,
                                      default_force_threshold=limits.force_threshold,
                                      realtime_config=sdk.RealtimeConfig.Enforce)


def test_waypoint_readback_refuses_zeroed_joint_target():
    sdk = Mock()
    point = sdk.JointWaypoint.return_value
    point.reference_type = sdk.ReferenceType.Absolute
    point.target.position = point.target.velocity = [0.] * 7
    q = (0., 0., 0., -2., 0., 2., .7)
    plan = home.WristTransfer(q, (*q[:6], .6), (0., 0., 0., 1.), q, home.LAB_TASK_START.wrist_factor)
    with pytest.raises(RuntimeError, match="disagrees with preview"):
        plan.motion(sdk)
    sdk.JointWaypointMotion.assert_not_called()


@pytest.mark.parametrize("measured,desired", [(-2.01, -.008), (.008, 2.01), (-2.01, -2.02)])
def test_wrist_velocity_fault_preserves_triggering_sample(rig, monkeypatch, measured, desired):
    rows = [wrist_frame(i, 0.) for i in range(10)]
    rows[6].dq[6], rows[6].dq_d[6] = measured, desired
    with pytest.raises(RuntimeError, match="task wrist velocity exceeded") as fault:
        mock_wrist_move(rig, monkeypatch, rows)
    assert "robot_time_ms=420" in str(fault.value)
    assert f"measured_dq7={measured} desired_dq7={desired} desired_limit_rad_s=2.0 measured_limit_rad_s=2.0" in str(fault.value)
    rig.robot.stop.assert_called_once()
    assert "stop_confirmed" in rig.events and "completed" not in rig.events

@pytest.mark.parametrize("confirmed", [True, False])
def test_wrist_trace_retains_trip_and_stop(rig, monkeypatch, tmp_path, confirmed):
    trace = home.HomeTrace("window_close", home.LAB_TASK_START)
    rows = [wrist_frame(i, 0.) for i in range(11)]
    rows[7].dq[6] = -2.019
    rows[7].dq_d[6] = -.008
    if not confirmed:
        rows[9].robot_mode.name = "Reflex"
    with pytest.raises(RuntimeError, match="task wrist velocity exceeded") as fault:
        mock_wrist_move(rig, monkeypatch, rows, polls=[True, True, False, False], trace=trace)
    rig.robot.stop.assert_called_once()
    rows[7].dq[6] = 0.
    summary = trace.save(tmp_path, fault.value)
    records = [json.loads(line) for line in Path(summary["path"]).read_text().splitlines()]
    samples = [r for r in records if r["event"] == "sample"]
    assert [r["phase"] for r in samples] == ["precheck"]*6 + ["motion"]*2 + ["stop"]*(3 if confirmed else 2)
    assert all(len(r[key]) == 7 for r in samples for key in ("q", "q_d", "dq", "dq_d"))
    assert samples[7]["dq"][6] == -2.019 and samples[7]["robot_time_ms"] == 490
    assert samples[-1]["robot_mode"] == ("Idle" if confirmed else "Reflex")
    assert summary["first_j7_exceedance"] == dict(robot_time_ms=490, measured_rad_s=-2.019, desired_rad_s=-.008)
    assert summary["max_motion_interval_ms"] == 70
    assert summary["stop_confirmed"] is confirmed and not summary["completed"]
    assert ("STOP UNCONFIRMED" in summary["error"]) != confirmed
    assert records[-1] == dict(event="summary", **summary)


def test_trace_bounded_and_no_report_for_non_wrist(tmp_path):
    trace = home.HomeTrace("window_close", home.LAB_TASK_START, capacity=2)
    trace.observe(wrist_frame(1, 0.))
    assert trace.save(tmp_path) is None
    trace.event("wrist_preview", target_q_rad=[0.]*7)
    trace.observe(object())
    summary = trace.save(tmp_path)
    assert summary["dropped"] == summary["unavailable"] == 1
    assert summary["peak_abs_dq7_rad_s"] is None

@pytest.mark.parametrize("measured,desired,trip", [
    (-.016182211499492463, -.006298352110301053, False),
    (2., 2., False), (-2.00001, 0., True), (0., -2.00001, True),
])
def test_wrist_measured_limit_and_trace_agree(tmp_path, measured, desired, trip):
    from panda_deployment.franky_readonly import FrankyReadOnlyBackend
    route = home.LAB_TASK_START
    raw = wrist_frame(0, 0.)
    reader = FrankyReadOnlyBackend(lambda: raw)
    plan = home.WristTransfer.plan(reader.read_state(), raw, home.HOME, start_xyzw("reach"),
                                   start_xyzw("window_close"), route)
    raw.dq[6], raw.dq_d[6] = measured, desired
    sample = reader.read_state()
    if trip:
        with pytest.raises(RuntimeError, match="wrist velocity exceeded"):
            plan.check_axes(sample, raw, route)
    else:
        plan.check_axes(sample, raw, route)
    trace = home.HomeTrace("window_close", route)
    trace.event("wrist_preview", target_q_rad=plan.end)
    trace.phase = "motion"
    trace.observe(raw)
    summary = trace.save(tmp_path)
    assert (summary["first_j7_exceedance"] is not None) == trip
    assert summary["limit_rad_s"] == summary["desired_limit_rad_s"] == 2.


@pytest.mark.parametrize("joint", range(6))
def test_lab_all_joints_feedback_only(joint):
    from panda_deployment.franky_readonly import FrankyReadOnlyBackend
    route = home.LAB_TASK_START
    raw = wrist_frame(0, 0.)
    reader = FrankyReadOnlyBackend(lambda: raw)
    plan = home.WristTransfer.plan(reader.read_state(), raw, home.HOME, start_xyzw("reach"),
                                   start_xyzw("window_close"), route)
    raw.dq[joint] = -.0061951
    plan.check_axes(reader.read_state(), raw, route)
    with pytest.raises(RuntimeError, match="corridor"):
        plan.check_axes(reader.read_state(), raw, route, resting=True)
    raw.dq[joint] = .5
    plan.check_axes(reader.read_state(), raw, route)
    raw.dq[joint] = -.50001
    with pytest.raises(RuntimeError, match="corridor"):
        plan.check_axes(reader.read_state(), raw, route)
    raw.dq[joint] = 0.
    raw.dq_d[joint] = .00501
    with pytest.raises(RuntimeError, match="corridor"):
        plan.check_axes(reader.read_state(), raw, route)
    raw.dq_d[joint] = 0.
    raw.q[joint] += .006
    with pytest.raises(RuntimeError, match="corridor"):
        plan.check_axes(reader.read_state(), raw, route)


@pytest.mark.parametrize("yaw,dx,expected", [
    (0., 0., "already_home"), (.04, 0., "cancelled"),
    (math.pi/2, 0., "cancelled"), (math.pi/2, .01, "Home XYZ")])
def test_zero_no_cartesian_fallback(rig, yaw, dx, expected):
    route = home.LAB_TASK_START
    states = iter(wrist_frame(i, yaw, dx=dx) for i in range(3))
    type(rig.robot).state = property(lambda _: next(states))
    waypoint_mock(rig.sdk)
    confirm = Mock(return_value=False)
    def start():
        home.run_home(rig.sdk, rig.robot, Limits.lab_task("button"), route,
                      lambda e, **kw: rig.events.append(e), startup_confirm=confirm,
                      monitor=lambda: None, wrist_zero=True)
    if expected == "already_home":
        start()
        assert rig.events[-1] == expected
        confirm.assert_not_called()
    else:
        with pytest.raises(RuntimeError, match=expected):
            start()
    if expected == "cancelled":
        confirm.assert_called_once_with("wrist")
        rig.sdk.RelativeDynamicsFactor.assert_called_once_with(.05, .05, .05)
        assert rig.sdk.JointState.call_args.args[0][-1, 0] == pytest.approx(.699)
    rig.sdk.CartesianMotion.assert_not_called()
    rig.robot.move.assert_not_called()


@pytest.mark.parametrize("zero", [False, True])
def test_button_start_and_explicit_zero(rig, zero):
    route = home.LAB_TASK_START
    start, end = math.pi/2, 0.
    n = 280
    def rows():
        for i in range(6):
            yield wrist_frame(i, start)
        for i in range(1, n+1):
            u = math.pi*i/n
            r = wrist_frame(5+i, start+(end-start)*(1-math.cos(u))/2)
            r.robot_mode.name = "Move"
            r.dq[6] = r.dq_d[6] = -(end-start)*math.sin(u)*math.pi/(2*n*.07)
            yield r
        for i in range(6, 11):
            yield wrist_frame(n+i, end)
    stream = rows()
    type(rig.robot).state = property(lambda _: next(stream))
    waypoint_mock(rig.sdk)
    rig.robot.poll_motion.side_effect = [True,True]+[False]*(n-1)+[True]
    home.run_home(rig.sdk, rig.robot, Limits.lab_task("button"), route,
                  lambda e, **kw: rig.events.append(e), startup_confirm=lambda kind: kind == "wrist",
                  monitor=lambda: None, wrist_zero=zero)
    rig.sdk.RelativeDynamicsFactor.assert_called_with(.05, .05, .05)
    assert rig.events[-1] == "completed"
    rig.robot.stop.assert_not_called()


def test_lab_wrist_guards_and_rest():
    from panda_deployment.franky_readonly import FrankyReadOnlyBackend
    route = home.LAB_TASK_START
    raw = wrist_frame(0, 0.)
    reader = FrankyReadOnlyBackend(lambda: raw)
    plan = home.WristTransfer.plan(reader.read_state(), raw, home.HOME, start_xyzw("reach"),
                                   start_xyzw("window_close"), route)
    raw.dq[6] = -2.
    plan.check_axes(reader.read_state(), raw, route)
    raw.dq[6] = 2.00001
    with pytest.raises(RuntimeError, match="wrist velocity exceeded"):
        plan.check_axes(reader.read_state(), raw, route)
    raw.dq[6] = 0.
    raw.dq_d[6] = .1305
    plan.check_axes(reader.read_state(), raw, route)
    with pytest.raises(RuntimeError, match="planner still moving"):
        plan.check_axes(reader.read_state(), raw, route, resting=True)
    raw.dq_d[6] = -2.00001
    with pytest.raises(RuntimeError, match="wrist velocity exceeded"):
        plan.check_axes(reader.read_state(), raw, route)
    raw.dq_d[6], raw.dq[6] = 0., .13
    with pytest.raises(RuntimeError, match="wrist velocity exceeded"):
        plan.check_axes(reader.read_state(), raw, route, resting=True)
    raw.dq[2] = .50001
    with pytest.raises(RuntimeError, match="measured J3"):
        plan.check_axes(reader.read_state(), raw, route)


@pytest.mark.parametrize("side", ["measured", "desired"])
def test_wrist_pairs_each_pose_with_its_own_joint(side):
    from panda_deployment.franky_readonly import FrankyReadOnlyBackend
    from panda_deployment.franky_motion import reference_pose
    route = home.LAB_TASK_START
    raw = wrist_frame(0, 0.)
    reader = FrankyReadOnlyBackend(lambda: raw)
    plan = home.WristTransfer.plan(reader.read_state(), raw, home.HOME, start_xyzw("reach"),
                                   start_xyzw("window_open"), route)
    # Each yaw residual is within 0.5 degrees, but cross-comparison gives 10.6 mrad.
    raw = wrist_frame(1, .56)
    raw.q_d[6] -= .0026
    raw.O_T_EE = frame(1, .552).O_T_EE
    raw.O_T_EE_d = frame(1, .5626).O_T_EE

    def check():
        sample = reader.read_state()
        desired = plan.check_axes(sample, raw, route)
        plan.check_path(sample, desired, *reference_pose(raw, joint=True), route)

    check()
    plan.check_rest(reader.read_state(), raw, *reference_pose(raw, joint=True), route)
    with pytest.raises(RuntimeError, match="expected yaw"):
        plan.check_rest(reader.read_state(), raw, *reference_pose(raw, joint=True), route.for_wrist_start())
    raw.O_T_EE = frame(1, .56 - math.radians(.5)).O_T_EE
    raw.O_T_EE_d = frame(1, .5626 - math.radians(.5)).O_T_EE
    check()
    if side == "measured":
        raw.O_T_EE = frame(1, .56 - math.radians(.501)).O_T_EE
    else:
        raw.O_T_EE_d = frame(1, .5626 - math.radians(.501)).O_T_EE
    with pytest.raises(RuntimeError, match=f"expected yaw .*{side}"):
        check()


@pytest.mark.parametrize("fault", [None, "short", "contact", "repeated", "rotation"])
def test_braking_interval_is_not_a_stationary_sample(rig, monkeypatch, fault):
    rows = [wrist_frame(i, 0.) for i in range(7)]
    rows[6].dq[6] = -2.01  # Force an abort while still checking a valid pose.
    for i in range(3):
        row = wrist_frame(i+7, .0142)
        row.time.to_msec = lambda i=i: 420 + 230 + i * 20
        rows.append(row)
    if fault == "short":
        rows.pop()
    elif fault == "contact":
        rows[7].joint_contact[0] = 1
    elif fault == "repeated":
        rows[7].time = rows[6].time
    elif fault == "rotation":
        rows[8].O_T_EE = frame(8, .0152).O_T_EE
    prefix = "STOP UNCONFIRMED.*" if fault else "^"
    with pytest.raises(RuntimeError, match=prefix + "task wrist velocity exceeded"):
        mock_wrist_move(rig, monkeypatch, rows, task="window_open")
    rig.robot.stop.assert_called_once()
    assert ("stop_confirmed" in rig.events) == (fault is None)
    assert "completed" not in rig.events

@pytest.mark.parametrize("deg,confirmed", [(.287, True), (.501, False)])
def test_stop_mid_wrist_checks_path_not_endpoint(rig, monkeypatch, deg, confirmed):
    rows = [wrist_frame(i, 0.) for i in range(10)]
    rows[6].dq[6] = -2.01
    for row in rows[7:]:
        row.O_T_EE = frame(0, math.radians(deg)).O_T_EE
    prefix = "^" if confirmed else "STOP UNCONFIRMED.*"
    with pytest.raises(RuntimeError, match=prefix + "task wrist velocity exceeded"):
        mock_wrist_move(rig, monkeypatch, rows, task="window_open")
    assert ("stop_confirmed" in rig.events) == confirmed
    assert "completed" not in rig.events


@pytest.mark.parametrize("deg,shortfall,error", [
    (.5, 0., None),
    (.501, 0., "Cartesian handoff disagrees"),
    (0., .0051, "wrist endpoint mismatch"),
])
def test_window_open_handoff_keeps_joint_endpoint_limit(rig, monkeypatch, deg, shortfall, error):
    target = math.pi / 2
    rows = [wrist_frame(i, target - .1) for i in range(6)]
    for i in range(6, 12):
        row = wrist_frame(i, target - shortfall)
        row.O_T_EE_c = frame(i, target + math.radians(deg)).O_T_EE
        rows.append(row)

    def transfer():
        mock_wrist_move(rig, monkeypatch, rows, "window_open", [True, True, True])

    if error:
        with pytest.raises(RuntimeError, match=error):
            transfer()
        assert "completed" not in rig.events
    else:
        transfer()
        assert rig.events[-1] == "completed"


def assert_lab_launch(cmd, task):
    assert cmd[:3] == ["roslaunch", "panda_deployment", "panda_hardware_controller.launch"]
    options = dict(item.split(":=", 1) for item in cmd[3:])
    assert options["ros_mode"] == "action-task"
    assert options["reviewed_home"] == options.get("lab_task", "reach") == task
    assert float(options["policy_hz"]) == 8
    assert options["confirm_fci_and_collision_settings"] == "true"
    assert not any(options.get(key) for key in ("limits", "reset_config", "action_preview_config"))


def test_push_cube_has_no_reviewed_hardware_start(monkeypatch):
    launch = Mock()
    monkeypatch.setattr(lab_task.subprocess, "call", launch)
    monkeypatch.setattr(lab_task.sys.stdin, "isatty", lambda: True)
    with pytest.raises(SystemExit) as exc:
        lab_task.main("controller", ["--task", "push_cube", "--start", "--reviewed-home",
                                     "--confirm-fci-and-collision-settings"])
    assert exc.value.code == 2
    launch.assert_not_called()


@pytest.mark.parametrize("task", ["reach", "button", *DYNAMIC_TASKS])
@pytest.mark.parametrize("failure", [0, 1, 2, 3, 4])
@pytest.mark.parametrize("extra", [[], ["--auto-init"]])
def test_auto_init_preflight_and_dispatch(monkeypatch, task, failure, extra, tmp_path):
    monkeypatch.setattr("panda_deployment.robot_state.XYZ_SOCKET", tmp_path / "fake.sock")
    monkeypatch.setattr("builtins.input", Mock(side_effect=AssertionError("unexpected prompt")))
    from scripts import lab_session
    spawn = Mock(return_value=0)
    monkeypatch.setattr(lab_session, "launch_when_ready", spawn)
    launch = Mock(side_effect=[9 if i == failure else 0 for i in range(1, 5)])
    monkeypatch.setattr(lab_task.subprocess, "call", launch)
    monkeypatch.setattr(lab_task.sys.stdin, "isatty", lambda: True)
    monkeypatch.setattr(lab_task.os, "tcgetpgrp", lambda fd: lab_task.os.getpgrp())
    monkeypatch.setenv("PANDA_ROBOT_ADDRESS", "mock")
    rc = lab_task.main("controller", ["--task", task, "--start", "--reviewed-home",
                                      "--confirm-fci-and-collision-settings", *extra])
    assert rc == (9 if failure else 0)
    calls = [c.args[0] for c in launch.call_args_list]
    assert len(calls) == (failure or 4)
    reviewed = ["--reviewed-home", "--confirm-fci-and-collision-settings"]
    assert calls[0][-5:] == ["--task", task, "--recover-startup", *reviewed]
    if len(calls) > 1:
        assert calls[1][-4:] == ["scripts/controller_state_test.py", task, "--read", "mock"]
    if len(calls) > 2:
        assert calls[2][-6:] == ["--task", task, "--prepare-controller", *reviewed, "--auto-init"]
    if len(calls) > 3:
        assert calls[3][-3:] == ["--prepare-task", task, "--after-home"]
    if failure:
        spawn.assert_not_called()
    else:
        spawn.assert_called_once()
        cmd, selected = spawn.call_args.args
        assert selected == task and spawn.call_args.kwargs == {"preview": False}
        assert_lab_launch(cmd, task)


def test_reviewed_start_rejects_background_terminal(monkeypatch):
    launch = Mock()
    monkeypatch.setattr(lab_task.subprocess, "call", launch)
    monkeypatch.setattr(lab_task.sys.stdin, "isatty", lambda: True)
    monkeypatch.setattr(lab_task.os, "tcgetpgrp", lambda fd: lab_task.os.getpgrp() + 1)
    monkeypatch.setenv("PANDA_ROBOT_ADDRESS", "mock")
    with pytest.raises(SystemExit):
        lab_task.main("controller", ["--task", "reach", "--start", "--reviewed-home",
                                    "--confirm-fci-and-collision-settings"])
    launch.assert_not_called()


@pytest.mark.parametrize("kind", ["home", "wrist"])
def test_auto_init_keeps_owner_check_without_prompt(monkeypatch, kind, capsys):
    ros = Mock()
    monkeypatch.setitem(lab_task.sys.modules, "rospy", ros)
    monkeypatch.setattr("builtins.input", Mock(side_effect=AssertionError("unexpected prompt")))
    owner = Mock()
    monkeypatch.setattr("panda_deployment.gripper.check_gripper_owner", owner)
    assert panda_cartesian_home.confirm_startup(kind, automatic=True)
    assert "Automatic initialization will" in capsys.readouterr().out
    owner.assert_called_once_with(ros)
    owner.side_effect = RuntimeError("owner lost")
    with pytest.raises(RuntimeError, match="owner lost"):
        panda_cartesian_home.confirm_startup(kind, automatic=True)


@pytest.mark.parametrize("task", ["reach", "button", *DYNAMIC_TASKS])
@pytest.mark.parametrize("extra", [[], ["--auto-init"]])
@pytest.mark.parametrize("flag", ["--when-ready", "--preview-ready"])
def test_controller_when_ready_only_after_home(monkeypatch, tmp_path, task, extra, flag):
    from scripts import lab_session
    from panda_deployment import robot_state
    spawn = Mock(return_value=0)
    launch = Mock(return_value=0)
    monkeypatch.setattr(lab_session, "launch_when_ready", spawn)
    monkeypatch.setattr(robot_state, "XYZ_SOCKET", tmp_path / "fake.sock")
    monkeypatch.setattr(lab_task.subprocess, "call", launch)
    monkeypatch.setattr(lab_task.sys.stdin, "isatty", lambda: True)
    monkeypatch.setattr(lab_task.os, "tcgetpgrp", lambda fd: lab_task.os.getpgrp())
    monkeypatch.setenv("PANDA_ROBOT_ADDRESS", "mock")
    args = ["--task", task, "--start", "--reviewed-home", "--confirm-fci-and-collision-settings",
            *extra, flag]
    launch.side_effect = [0, 0, 0, 9]
    assert lab_task.main("controller", args) == 9
    spawn.assert_not_called()
    launch.side_effect = None
    assert lab_task.main("controller", args) == 0
    spawn.assert_called_once()
    assert spawn.call_args.kwargs == {"preview": flag == "--preview-ready"}
    cmd, selected = spawn.call_args.args
    assert selected == task
    assert_lab_launch(cmd, task)
    robot_state.XYZ_SOCKET.touch()
    with pytest.raises(SystemExit):
        lab_task.main("controller", args)
    assert launch.call_count == 8

def test_hammer_open_x_home_rejects_legacy_policy_id():
    from panda_deployment.lab_tasks import LAB_POLICY_IDS, TASK_BY_POLICY
    assert start_xyzw("hammer") == start_xyzw("button") == (0., 0., 0., 1.)
    assert LAB_POLICY_IDS["hammer"] == "panda-hammer-lab-real-v2-fix2-open-x"
    assert "panda-hammer-lab-v3-sim" not in TASK_BY_POLICY
    assert "panda-hammer-lab-v3-sim-open-x" not in TASK_BY_POLICY


def test_cartesian_lab_completion_uses_sdk_and_rest(rig):
    # Both measured and commanded remain outside the former endpoint limits.
    rows = [frame(i, math.radians(.6), .004) for i in range(9)]
    run(rig, "reach", rows, Mock(return_value=True))
    rig.robot.move.assert_called_once_with("home", asynchronous=True)
    assert rig.events[-1] == "completed"


@pytest.mark.parametrize("mode", ["Idle", "Reflex", "Move", "UserStopped", "Guiding"])
def test_startup_recovery_only_when_inactive(mode):
    robot = Mock()
    robot.state.robot_mode.name = mode
    robot.poll_motion.return_value = True
    monitor = Mock()
    if mode in ("Idle", "Reflex"):
        panda_cartesian_home.recover_startup(robot, monitor)
        robot.recover_from_errors.assert_called_once_with()
        assert monitor.call_count == 2
    else:
        with pytest.raises(RuntimeError, match="Startup recovery"):
            panda_cartesian_home.recover_startup(robot, monitor)
        robot.recover_from_errors.assert_not_called()
    robot.move.assert_not_called()


def test_startup_recovery_failure_never_retries():
    robot = Mock()
    robot.state.robot_mode.name = "Reflex"
    robot.recover_from_errors.return_value = False
    with pytest.raises(RuntimeError, match="recovery failed"):
        panda_cartesian_home.recover_startup(robot, Mock())
    robot.recover_from_errors.assert_called_once_with()
    robot.move.assert_not_called()
