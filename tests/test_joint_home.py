"""No FCI, ROS, or SDK required."""
import json
import subprocess
from dataclasses import asdict
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from panda_deployment import joint_home as home
from panda_deployment.franky_motion import Limits

ROOT = Path(__file__).resolve().parents[1]
START = (home.HOME_Q[0] - 0.02,) + home.HOME_Q[1:]


@pytest.fixture
def rig(monkeypatch, tmp_path):
    monkeypatch.setattr(home.time, "sleep", lambda _: None)
    model = json.loads((ROOT / "configs/defaults/simulation.json").read_text())
    model.pop("offline_only")
    model["motion_timeout_s"] = 2
    site = tmp_path / "fake.json"
    site.write_text(json.dumps(model))
    limits = Limits.load(site, require_approved_dynamics=True)
    file = tmp_path / "route.json"
    file.write_text(json.dumps(dict(route_review="synthetic", min_q_rad=[x - .1 for x in home.HOME_Q],
                                    max_q_rad=[x + .1 for x in home.HOME_Q],
                                    joint_dynamics_factors=[.011, .012, .013],
                                    max_tracking_error_rad=.01,
                                    home_tolerance_rad=.001)))
    route = home.JointRoute.load(file)
    sdk = SimpleNamespace(JointState=Mock(), JointWaypoint=Mock(), RelativeDynamicsFactor=Mock(),
                          JointWaypointMotion=Mock(return_value="home"),
                          ReferenceType=SimpleNamespace(Absolute="absolute"),
                          JointPositionStopMotion=Mock(return_value="brake"))
    robot = Mock()
    robot.poll_motion.return_value = True
    robot.join_motion.return_value = True
    events = []

    def run(states, confirm=True):
        robot.__class__.state = property(lambda _: next(frames))
        frames = iter(states)
        home.run_home(sdk, robot, limits, route, lambda: confirm, lambda event, **kw: events.append(event))

    return SimpleNamespace(**locals())


def frame(i, q=START, **fields):
    data = dict(q=q, q_d=q, dq=[0]*7, dq_d=[0]*7, current_errors=[],
                robot_mode=SimpleNamespace(name="Idle"), time=SimpleNamespace(to_msec=lambda: 20*i),
                joint_contact=[0]*7, joint_collision=[0]*7, cartesian_contact=[0]*6, cartesian_collision=[0]*6,
                O_T_EE=[1,0,0,0, 0,1,0,0, 0,0,1,0, .4,.2,.3,1])
    return SimpleNamespace(**dict(data, **fields))


def before():
    return [frame(i) for i in range(4)]


def test_wrapper_offline(rig):
    cmd = [str(ROOT / "scripts/panda_reset"), "--joint-home"]
    assert json.loads(subprocess.check_output(cmd))["execution_disabled"]
    args = ["--config", str(rig.file), "--limits", str(rig.site)]
    result = json.loads(subprocess.check_output(cmd + args + ["--start-q", *map(str, START)]))
    assert tuple(result["dynamics_factors"]) == rig.route.joint_dynamics_factors
    assert result["measured_ee_speed_limit_m_s"] == rig.limits.max_speed
    assert tuple(result["target_q_rad"]) == home.HOME_Q
    assert result["delta_q_rad"][0] == pytest.approx(.02)
    assert subprocess.run(cmd + args + ["--execute"], stdin=subprocess.DEVNULL).returncode != 0


@pytest.mark.parametrize("changes", [dict(target_q_rad=START), dict(relative_dynamics_factor=1),
                                     dict(max_tracking_error_rad=float("nan")), dict(timeout_s=1), dict(max_abs_dq_rad_s=.1),
                                     dict(min_q_rad=home.HOME_Q), dict(route_review="")])
def test_bad_route(rig, changes):
    rig.file.write_text(json.dumps(dict(asdict(rig.route), **changes)))
    with pytest.raises(ValueError):
        home.JointRoute.load(rig.file)


def test_return(rig):
    rig.robot.poll_motion.side_effect = [True, True, False, True]
    rig.run(before() + [frame(4, robot_mode=SimpleNamespace(name="Move"))] +
            [frame(i, home.HOME_Q) for i in range(5, 8)])
    rig.robot.move.assert_called_once_with("home", asynchronous=True)
    assert tuple(rig.sdk.JointState.call_args[0][0].flatten()) == home.HOME_Q
    rig.sdk.JointWaypoint.assert_called_once_with(rig.sdk.JointState.return_value, "absolute")
    rig.sdk.RelativeDynamicsFactor.assert_called_once_with(*rig.route.joint_dynamics_factors)
    rig.sdk.JointWaypointMotion.assert_called_once_with(
        [rig.sdk.JointWaypoint.return_value], relative_dynamics_factor=rig.sdk.RelativeDynamicsFactor.return_value,
        return_when_finished=True)
    assert rig.events == ["preview", "completed"]


@pytest.mark.parametrize("q,expected", [(home.HOME_Q, "already_home"), (START, "cancelled")])
def test_skip(rig, q, expected):
    rig.run([frame(i, q) for i in range(2)], False)
    rig.robot.move.assert_not_called()
    assert rig.events[-1] == expected


def test_recheck(rig):
    with pytest.raises(RuntimeError, match="moved"):
        rig.run(before()[:2] + [frame(i, home.HOME_Q) for i in (2,3)])
    rig.robot.move.assert_not_called()


@pytest.mark.parametrize("bad", [
    frame(4, joint_contact=[1]*7), frame(4, cartesian_collision=[1]*6),
    frame(4, q_d=home.HOME_Q), frame(4, dq=[float("nan")]*7), frame(4, dq_d=[float("nan")]*7),
    frame(4, [0]*7), frame(3), frame(4, current_errors=["joint_reflex"]),
    frame(4, robot_mode=SimpleNamespace(name="Reflex")),
])
def test_stop(rig, bad):
    rig.robot.poll_motion.side_effect = [True, True, False]
    with pytest.raises((RuntimeError, ValueError)):
        rig.run(before() + [bad, frame(5), frame(6)])
    rig.robot.move.assert_called_with("brake", asynchronous=True)
    assert rig.events[-1] == "stop_confirmed"


def test_reject_bad_landing(rig):
    with pytest.raises(RuntimeError, match="endpoint"):
        rig.run(before() + [frame(i) for i in range(4,8)])
    assert "completed" not in rig.events


def test_stop_fallback(rig):
    rig.robot.move.side_effect = [None, RuntimeError("brake failed")]
    rig.robot.poll_motion.side_effect = [True, True, False, False]
    with pytest.raises(RuntimeError, match="contact"):
        rig.run(before() + [frame(4, joint_contact=[1]*7), frame(5), frame(6)])
    rig.robot.stop.assert_called_once()
    assert rig.events[-1] == "stop_confirmed"


def test_stop_not_joined(rig):
    rig.robot.poll_motion.side_effect = [True, True, False]
    rig.robot.join_motion.return_value = False
    with pytest.raises(RuntimeError, match="STOP UNCONFIRMED"):
        rig.run(before() + [frame(4, joint_contact=[1]*7)])
    assert rig.robot.stop.call_count == 2


def test_timeout(rig, monkeypatch):
    clock = iter([0.0])
    monkeypatch.setattr(home.time, "monotonic", lambda: next(clock, 3.0))
    with pytest.raises(RuntimeError, match="timeout"):
        rig.run(before() + [frame(i) for i in range(4,7)])
    assert rig.events[-1] == "stop_confirmed"


def test_interrupted(rig):
    rig.robot.move.side_effect = [KeyboardInterrupt(), None]
    rig.robot.poll_motion.side_effect = [True, True, False]
    with pytest.raises(KeyboardInterrupt):
        rig.run(before() + [frame(4), frame(5)])
    rig.robot.move.assert_called_with("brake", asynchronous=True)
    assert rig.events[-1] == "stop_confirmed"


def test_rejected_submission_does_not_start_stop_trajectory(rig):
    rig.robot.move.side_effect = RuntimeError("rejected")
    with pytest.raises(RuntimeError, match="rejected"):
        rig.run(before() + [frame(4), frame(5)])
    rig.robot.move.assert_called_once()
    assert rig.events[-1] == "stop_confirmed"


def test_stop_missing_feedback(rig):
    with pytest.raises(RuntimeError, match="STOP UNCONFIRMED"):
        rig.run(before() + [frame(4, joint_contact=[1]*7)])


def test_same_measured_ee_speed_guard_as_task(rig):
    fast = frame(4)
    fast.O_T_EE[12] += 0.001  # 50 mm/s, above the shared 10 mm/s fixture
    rig.robot.poll_motion.side_effect = [True, True, False]
    with pytest.raises(RuntimeError, match="linear speed"):
        rig.run(before() + [fast, frame(5), frame(6)])
    assert rig.events[-1] == "stop_confirmed"


@pytest.mark.parametrize("value", [None, [], [1, 1], [True, 1, 1], [0, 1, 1],
                                   [1, -1, 1], [1, 1, 1.01], [1, float("nan"), 1]])
def test_require_reviewed_joint_factors(rig, value):
    data = json.loads(rig.file.read_text())
    if value is None:
        del data["joint_dynamics_factors"]
    else:
        data["joint_dynamics_factors"] = value
    rig.file.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="joint_dynamics_factors"):
        home.JointRoute.load(rig.file)


def test_cartesian_and_home_pass_independent_factors(rig):
    from panda_deployment.franky_motion import cartesian_motion
    rig.sdk.Affine = Mock()
    rig.sdk.CartesianMotion = Mock()
    cartesian_motion(rig.sdk, (.4, 0, .3), (0, 0, 0, 1), rig.limits.dynamics, hold=False)
    home.joint_motion(rig.sdk, rig.route)
    first, second = rig.sdk.RelativeDynamicsFactor.call_args_list
    assert first[0] == rig.limits.dynamics.factors
    assert second[0] == rig.route.joint_dynamics_factors
    assert first != second
