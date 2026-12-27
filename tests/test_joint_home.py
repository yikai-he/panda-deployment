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


def test_quarantine(rig):
    with pytest.raises(RuntimeError, match="quarantined"):
        home.joint_motion(rig.sdk, rig.route)
    with pytest.raises(RuntimeError, match="quarantined"):
        rig.run(before())
    rig.robot.move.assert_not_called()
    rig.sdk.JointPositionStopMotion.assert_not_called()
