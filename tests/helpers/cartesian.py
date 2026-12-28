"""Synthetic Cartesian home fixture. No device connections."""
import json
import math
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from panda_deployment import cartesian_home as home
from panda_deployment.franky_motion import Limits

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture
def rig(tmp_path, monkeypatch):
    monkeypatch.setattr(home.time, "sleep", lambda _: None)
    model = json.loads((ROOT / "configs/defaults/simulation.json").read_text())
    model.pop("offline_only")
    model["workspace_min_base_m"] = [.2, -.5, .2]
    site = tmp_path / "synthetic.json"
    site.write_text(json.dumps(model))
    limits = Limits.load(site, require_approved_dynamics=True)
    home_limits = replace(limits, workspace_min=(.2,-.5,.1), workspace_max=(.8,.5,.5))
    route = home.HomePoseLimits(1., .00005, .001)
    sdk = SimpleNamespace(Affine=Mock(), ReferenceType=SimpleNamespace(Absolute="absolute"),
                          RelativeDynamicsFactor=Mock(), CartesianMotion=Mock(return_value="home"),
                          FinalBrake=Mock(return_value="stop"), CartesianPoseStopMotion=Mock(return_value="stop"))
    robot = Mock()
    robot.poll_motion.return_value = True
    robot.join_motion.return_value = True
    events = []

    def run(states):
        frames = iter(states)
        type(robot).state = property(lambda _: next(frames))
        home.run_home(sdk, robot, home_limits, route, lambda e, **kw: events.append(e))

    return SimpleNamespace(**locals())


def frame(i, angle=.01, dx=0., **kw):
    c, s = math.cos(angle), math.sin(angle)
    pose = [c,s,0,0, -s,c,0,0, 0,0,1,0, home.HOME[0]+dx,*home.HOME[1:],1]
    fields = dict(O_T_EE=pose, O_T_EE_c=pose, F_T_EE=home.MA_F_T_EE, q=[0]*7, dq=[0]*7,
                  time=SimpleNamespace(to_msec=lambda: 20*i), robot_mode=SimpleNamespace(name="Idle"),
                  current_errors=[], joint_contact=[0]*7, joint_collision=[0]*7,
                  cartesian_contact=[0]*6, cartesian_collision=[0]*6, O_dP_EE_c=[0]*6, O_ddP_EE_c=[0]*6)
    return SimpleNamespace(**dict(fields, **kw))


def waypoint_mock(sdk):
    for name in ("JointPositionStopMotion", "JointState", "JointWaypoint", "JointWaypointMotion"):
        setattr(sdk, name, Mock())

    def make_point(state, ref):
        point = Mock(reference_type=ref)
        point.target.position = sdk.JointState.call_args.args[0][:, 0]
        point.target.velocity = [0.] * 7
        return point
    sdk.JointWaypoint.side_effect = make_point
