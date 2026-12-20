"""Only synthetic states and SDK mocks. No ROS or FCI."""
import json
import math
import subprocess
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from panda_deployment import cartesian_home as home
from panda_deployment.franky_motion import Limits
from scripts import panda_cartesian_home as cli

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def rig(tmp_path, monkeypatch):
    monkeypatch.setattr(home.time, "sleep", lambda _: None)
    model = json.loads((ROOT / "configs/defaults/simulation.json").read_text())
    model.pop("offline_only")
    model["workspace_min_base_m"] = [.2, -.5, .2]
    site = tmp_path / "synthetic.json"
    site.write_text(json.dumps(model))
    limits = Limits.load(site, require_approved_dynamics=True)
    config = tmp_path / "home.json"
    data = dict(workspace_min_base_m=[.2, -.5, .1],
                workspace_max_base_m=[.8, .5, .5], max_angular_speed_rad_s=1.,
                home_tolerance_m=.00005, home_tolerance_rad=.001)
    config.write_text(json.dumps(data))
    route = home.CartesianRoute.load(config, limits)
    sdk = SimpleNamespace(Affine=Mock(), ReferenceType=SimpleNamespace(Absolute="absolute"),
                          RelativeDynamicsFactor=Mock(), CartesianMotion=Mock(return_value="home"),
                          CartesianPoseStopMotion=Mock(return_value="stop"))
    robot = Mock()
    robot.poll_motion.return_value = True
    robot.join_motion.return_value = True
    events = []

    def run(states):
        frames = iter(states)
        type(robot).state = property(lambda _: next(frames))
        home.run_home(sdk, robot, limits, route, lambda e, **kw: events.append(e))

    return SimpleNamespace(**locals())


def frame(i, angle=.01, dx=0., **kw):
    c, s = math.cos(angle), math.sin(angle)
    pose = [c,s,0,0, -s,c,0,0, 0,0,1,0, home.HOME[0]+dx,*home.HOME[1:],1]
    fields = dict(O_T_EE=pose, O_T_EE_c=pose, F_T_EE=home.MA_F_T_EE, q=[0]*7, dq=[0]*7,
                  time=SimpleNamespace(to_msec=lambda: 20*i), robot_mode=SimpleNamespace(name="Idle"),
                  current_errors=[], joint_contact=[0]*7, joint_collision=[0]*7,
                  cartesian_contact=[0]*6, cartesian_collision=[0]*6, O_dP_EE_c=[0]*6, O_ddP_EE_c=[0]*6)
    return SimpleNamespace(**dict(fields, **kw))


def before():
    return [frame(i) for i in range(4)]


def test_wrapper_and_no_unattended_execution(rig, monkeypatch, capsys):
    cmd = [str(ROOT / "scripts/panda_reset"), "--cartesian-home"]
    result = json.loads(subprocess.check_output(cmd))
    assert result["execution_disabled"] and not result["gripper_commands"]
    backend = Mock()
    monkeypatch.setattr(cli, "open_robot", backend)
    args = ["--config", str(rig.config), "--limits", str(rig.site)]
    assert cli.main(args) == 0
    assert "route_review" not in json.loads(capsys.readouterr().out)["route"]
    with pytest.raises(SystemExit):
        cli.main(args + ["--execute-direct"])
    monkeypatch.setattr(cli.sys.stdin, "isatty", lambda: False)
    with pytest.raises(SystemExit):
        cli.main(args + ["--execute-direct", "--confirm-fci-and-collision-settings"])
    monkeypatch.setattr(cli, "check_sdk", lambda: {"matches_target_python_abi_and_versions": True})
    monkeypatch.setitem(cli.sys.modules, "franky", rig.sdk)
    rig.sdk.RobotState = SimpleNamespace()
    with pytest.raises(RuntimeError, match="F_T_EE"):
        cli.main(args + ["--check-sdk"])
    rig.sdk.RobotState = frame(0)
    assert cli.main(["--limits", str(rig.site), "--check-sdk"]) == 0
    rig.sdk.CartesianPoseStopMotion.assert_called_once()
    backend.assert_not_called()


@pytest.mark.parametrize("changes", [dict(workspace_min_base_m=[.2, -.5, .2]),
    dict(max_angular_speed_rad_s=0), dict(home_tolerance_m=float("nan")), dict(home_tolerance_rad=True),
    dict(target=[0,0,0]), dict(offline_only=True)])
def test_bad_configuration(rig, changes):
    rig.config.write_text(json.dumps(dict(rig.data, **changes)))
    with pytest.raises(ValueError):
        home.CartesianRoute.load(rig.config, rig.limits)


@pytest.mark.parametrize("dx,angle", [(0,.01), (.00015,0), (.00015,.01)])
def test_absolute_pose(rig, dx, angle):
    rig.run([frame(i, angle, dx) for i in range(4)] + [frame(i,0) for i in range(4,7)])
    assert rig.events == ["start_state", "completed"]
    assert not rig.limits.contains(home.HOME)
    rig.sdk.Affine.assert_called_once_with(translation=(.435,-.038,.149), quaternion=(0,0,0,1))
    rig.sdk.CartesianMotion.assert_called_once_with(rig.sdk.Affine.return_value, "absolute",
        relative_dynamics_factor=rig.sdk.RelativeDynamicsFactor.return_value, return_when_finished=True)
    rig.sdk.RelativeDynamicsFactor.assert_called_once_with(*rig.limits.dynamics.factors)
    fast = replace(rig.limits, dynamics=replace(rig.limits.dynamics, velocity_m_s=.1))
    assert home.factors(fast)[0] == .05
    rig.robot.move.assert_called_once_with("home", asynchronous=True)
    rig.robot.recover_from_errors.assert_not_called()


def test_skip(rig):
    rig.run([frame(i,0) for i in range(2)])
    assert rig.events[-1] == "already_home"
    rig.robot.move.assert_not_called()


def test_no_large_rotation_on_direct_return(rig):
    with pytest.raises(RuntimeError, match="orientation"):
        rig.run([frame(i,.1) for i in range(4)])
    rig.robot.move.assert_not_called()


@pytest.mark.parametrize("bad", [frame(0, dx=.4), frame(0, F_T_EE=frame(0).O_T_EE),
    frame(0, O_T_EE_c=frame(0, math.pi).O_T_EE), frame(0, current_errors=["cartesian_reflex"]),
    frame(0, O_dP_EE_c=[.1]*6), frame(0, O_T_EE_c=frame(0,dx=.04).O_T_EE)])
def test_bad_start(rig, bad):
    with pytest.raises(RuntimeError):
        rig.run([bad])
    rig.robot.move.assert_not_called()


def test_start_change(rig):
    with pytest.raises(RuntimeError, match="moved"):
        rig.run(before()[:2] + [frame(i, .015) for i in (2,3)])
    rig.robot.move.assert_not_called()


@pytest.mark.parametrize("bad", [frame(4,cartesian_contact=[1]*6), frame(4,angle=.1),
                                  frame(4,dx=.001), frame(3), frame(4,current_errors=["cartesian_reflex"])])
def test_stop(rig, bad):
    rig.robot.poll_motion.side_effect = [True, True, False]
    with pytest.raises(RuntimeError):
        rig.run(before()+[bad,frame(5),frame(6)])
    rig.robot.move.assert_called_with("stop", asynchronous=True)
    assert rig.events[-1] == "stop_confirmed"


def test_failed_stop_preserves_reason(rig):
    with pytest.raises(RuntimeError, match="STOP UNCONFIRMED.*cartesian_reflex"):
        rig.run(before()+[frame(4,current_errors=["cartesian_reflex"])])


def test_wrong_endpoint(rig):
    with pytest.raises(RuntimeError, match="endpoint"):
        rig.run(before()+[frame(i) for i in range(4,8)])
    assert "completed" not in rig.events


def test_timeout(rig, monkeypatch):
    ticks = iter([0.])
    monkeypatch.setattr(home.time, "monotonic", lambda: next(ticks, 100.))
    with pytest.raises(RuntimeError, match="timeout"):
        rig.run(before()+[frame(i) for i in range(4,7)])
    assert rig.events[-1] == "stop_confirmed"


def test_ma20_without_json(rig, capsys):
    model = json.loads(rig.site.read_text())
    model.update(workspace_min_base_m=[.415, -.058, .129], workspace_max_base_m=[.455, -.018, .169])
    rig.site.write_text(json.dumps(model))
    assert cli.main(["--limits", str(rig.site)]) == 0
    data = json.loads(capsys.readouterr().out)
    assert data["execution_disabled"] and "route_review" not in data["route"]
    limits = Limits.load(rig.site, require_approved_dynamics=True)
    route = home.CartesianRoute.resolve(limits)
    assert route.max_angular_speed_rad_s == .016
    sample = SimpleNamespace(ee_position_base_m=(.43460139, -.03787025, .14851935),
                             ee_quaternion_base_xyzw=(math.sin(.0015718/2), 0, 0, math.cos(.0015718/2)))
    assert route.at_home(sample, home.HOME, home.XYZW)
    assert not route.at_home(sample, (.437, -.038, .149), home.XYZW)
    assert not route.at_home(sample, home.HOME, (math.sin(.002), 0, 0, math.cos(.002)))
    with pytest.raises(ValueError, match="tracking"):
        home.CartesianRoute.resolve(replace(limits, tracking_error_limit_m=.0005))
    with pytest.raises(ValueError, match="workspace"):
        home.CartesianRoute.resolve(rig.limits)


@pytest.mark.parametrize("samples", [1, 25])
def test_direct_entry_from_x_test_never_prompts(rig, monkeypatch, tmp_path, samples):
    model = json.loads(rig.site.read_text())
    model.update(workspace_min_base_m=[.415, -.058, .129], workspace_max_base_m=[.455, -.018, .169])
    rig.site.write_text(json.dumps(model))
    monkeypatch.setattr(cli.sys.stdin, "isatty", lambda: True)
    monkeypatch.setattr("builtins.input", lambda *_: pytest.fail("unexpected prompt"))
    monkeypatch.setattr(cli, "check_sdk", lambda: {"matches_target_python_abi_and_versions": True})
    monkeypatch.setitem(cli.sys.modules, "franky", rig.sdk)
    monkeypatch.setenv("PANDA_ROBOT_ADDRESS", "mock")
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(tmp_path))
    monkeypatch.setattr(cli.signal, "signal", Mock())
    rig.sdk.RobotState = frame(0)
    start = (.43529446, -.03775815, .14729869)
    states = [frame(i, 0) for i in range(4 + samples + 2)]
    for i, state in enumerate(states):
        u = min(1., max(0., (i - 3) / samples))
        fraction = (1 - math.cos(math.pi * u)) / 2
        state.O_T_EE[12:15] = [a + (b-a)*fraction for a, b in zip(start, home.HOME)]
        if 0 < u < 1:
            state.robot_mode.name = "Move"
    rig.robot.poll_motion.side_effect = [True, True] + [False]*(samples-1) + [True, True]
    frames = iter(states)
    type(rig.robot).state = property(lambda _: next(frames))
    backend = Mock(return_value=(rig.sdk, rig.robot))
    monkeypatch.setattr(cli, "open_robot", backend)
    args = ["--limits", str(rig.site), "--confirm-fci-and-collision-settings"]
    with pytest.raises(SystemExit):
        cli.main(args + ["--execute"])
    backend.assert_not_called()
    if samples == 1:
        with pytest.raises(RuntimeError, match="estimated linear speed exceeded"):
            cli.main(args + ["--execute-direct"])
    else:
        assert cli.main(args + ["--execute-direct"]) == 0
    rig.robot.move.assert_called_once_with("home", asynchronous=True)


def test_legacy_review_metadata_is_optional(rig):
    for value in (None, "old"):
        rig.config.write_text(json.dumps(dict(rig.data, route_review=value)))
        assert home.CartesianRoute.resolve(rig.limits, rig.config) == rig.route
