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

from helpers.cartesian import frame, waypoint_mock

ROOT = Path(__file__).resolve().parents[1]


def before():
    return [frame(i) for i in range(4)]


def test_wrapper_and_no_unattended_execution(rig, monkeypatch, capsys):
    cmd = [str(ROOT / "scripts/panda_reset"), "--cartesian-home"]
    result = json.loads(subprocess.check_output(cmd))
    assert result["execution_disabled"] and not result["gripper_commands"]
    assert result["route"]["start_orientation_limit_deg"] == 5
    backend = Mock()
    monkeypatch.setattr(cli, "open_robot", backend)
    args = []
    for option in ("--config", "--limits"):
        with pytest.raises(SystemExit):
            cli.main([option, str(rig.site), "--execute-direct", "--confirm-fci-and-collision-settings"])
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
    waypoint_mock(rig.sdk)
    install = Mock()
    monkeypatch.setattr("panda_deployment.franky_sdk.install_brake", install)
    assert cli.main(["--check-sdk"]) == 0
    install.assert_called_once()
    rig.sdk.CartesianPoseStopMotion.assert_called_once()
    backend.assert_not_called()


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
    rig.run([frame(i,0) for i in range(3)])
    assert rig.events[-1] == "already_home"
    rig.robot.move.assert_not_called()


@pytest.mark.parametrize("degrees", [3.0938066058, 4.999, 5.0])
def test_direct_return_start_limit(rig, degrees):
    angle = math.radians(degrees)
    rig.robot.poll_motion.side_effect = [True, True] + [False] * 5 + [True]
    states = [frame(i, angle) for i in range(4)]
    states.extend(frame(3+i, angle * (6-i) / 6) for i in range(1, 7))
    rig.run(states + [frame(10, 0), frame(11, 0)])
    rig.robot.move.assert_called_once_with("home", asynchronous=True)


@pytest.mark.parametrize("measured,commanded,reason", [
    (5.001, 4.9, "within 5 degrees"), (4.9, 5.001, "within 5 degrees"),
    (3.1, 2.0, "orientations disagree"),
])
def test_direct_return_rejects_bad_orientation(rig, measured, commanded, reason):
    with pytest.raises(RuntimeError, match=reason):
        rig.run([frame(i, math.radians(measured), O_T_EE_c=frame(i, math.radians(commanded)).O_T_EE)
                 for i in range(4)])
    rig.robot.move.assert_not_called()


@pytest.mark.parametrize("bad", [frame(0, dx=.4), frame(0, F_T_EE=frame(0).O_T_EE),
    frame(0, O_T_EE_c=frame(0, math.pi).O_T_EE), frame(0, current_errors=["cartesian_reflex"]),
    frame(0, O_dP_EE_c=[.1]*6), frame(0, O_T_EE_c=frame(0,dx=.04).O_T_EE)])
def test_bad_start(rig, bad):
    with pytest.raises(RuntimeError):
        rig.run([bad])
    rig.robot.move.assert_not_called()


def test_lab_home_observed_pose_skips_move(rig):
    states = iter(frame(i, math.radians(.181511426), .001289, O_T_EE_c=frame(i, 0).O_T_EE)
                  for i in range(3))
    type(rig.robot).state = property(lambda _: next(states))
    emit = Mock()
    home.run_home(rig.sdk, rig.robot, rig.home_limits, home.LAB_TASK_START, emit)
    emit.assert_called_with("already_home")
    rig.robot.move.assert_not_called()


def test_lab_home_joint_drift_still_rejected(rig):
    states = iter(before()[:3] + [frame(3, q=[.003] + [0]*6)])
    type(rig.robot).state = property(lambda _: next(states))
    with pytest.raises(RuntimeError, match="moved"):
        home.run_home(rig.sdk, rig.robot, rig.home_limits, home.LAB_TASK_START, Mock())
    rig.robot.move.assert_not_called()


def test_start_change(rig):
    with pytest.raises(RuntimeError, match="moved"):
        rig.run(before()[:3] + [frame(3, .015)])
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
    with pytest.raises(RuntimeError, match="endpoint mismatch: measured .* rad, commanded .* rad"):
        rig.run(before()+[frame(i) for i in range(4,8)])
    assert "completed" not in rig.events


def test_timeout(rig, monkeypatch):
    ticks = iter([0.])
    monkeypatch.setattr(home.time, "monotonic", lambda: next(ticks, 100.))
    with pytest.raises(RuntimeError, match="timeout"):
        rig.run(before()+[frame(i) for i in range(4,7)])
    assert rig.events[-1] == "stop_confirmed"


def test_shared_limits_without_json(monkeypatch, capsys):
    monkeypatch.setattr(Limits, "load", lambda *a, **k: pytest.fail("unexpected file load"))
    assert cli.main(["--dry-run"]) == 0
    data = json.loads(capsys.readouterr().out)
    limits = Limits.lab_reach()
    assert data["execution_disabled"] and not data["gripper_commands"]
    assert data["configuration_path"] == limits.configuration_path
    assert tuple(data["dynamics_factors"]) == limits.dynamics.factors == (.05,)*3
    assert data["measured_ee_speed_warning_m_s"] == limits.measured_ee_speed_warning_m_s == .040
    assert data["measured_ee_speed_limit_m_s"] == limits.max_speed == .080
    assert tuple(data["route"]["workspace_min_base_m"]) == limits.workspace_min
    assert tuple(data["route"]["workspace_max_base_m"]) == limits.workspace_max
    assert data["route"]["home_tolerance_m"] == .003
    assert data["route"]["home_tolerance_rad"] == math.radians(.5)
    route = home.MA_START
    assert route.max_angular_speed_rad_s == .016
    sample = SimpleNamespace(ee_position_base_m=(.43460139, -.03787025, .14851935),
                             ee_quaternion_base_xyzw=(math.sin(.0015718/2), 0, 0, math.cos(.0015718/2)))
    assert route.at_home(sample, home.HOME, home.XYZW)
    assert not route.at_home(sample, (.437, -.038, .149), home.XYZW)
    assert not route.at_home(sample, home.HOME, (math.sin(.002), 0, 0, math.cos(.002)))

@pytest.mark.parametrize("flag", ["--prepare-controller", "--execute-direct"])
def test_home_quarantine_before_connection(monkeypatch, flag, capsys):
    backend = Mock()
    monkeypatch.setattr(cli, "open_robot", backend)
    with pytest.raises(SystemExit):
        cli.main([flag, "--task", "button", "--confirm-fci-and-collision-settings"])
    assert ("quarantined" if flag == "--prepare-controller" else "unrecognized arguments") in capsys.readouterr().err
    backend.assert_not_called()


@pytest.mark.parametrize("limits", [replace(Limits.lab_reach(), tracking_error_limit_m=.0005),
                                    replace(Limits.lab_reach(), workspace_min=(.415,-.058,.2))])
def test_invalid_home_bounds(rig, limits):
    with pytest.raises(ValueError, match="workspace and tracking"):
        home.run_home(rig.sdk, rig.robot, limits, home.MA_START, Mock())
    rig.robot.move.assert_not_called()


@pytest.mark.parametrize("index", range(4))
def test_home_single_joint_six_transient(rig, index):
    states = before()
    states[index].dq[5] = .005328
    extra = int(index >= 2)
    if extra:
        states.append(frame(4))
    rig.run(states + [frame(i, 0) for i in range(len(states), len(states)+3)])
    rig.robot.move.assert_called_once_with("home", asynchronous=True)
    assert rig.events[-1] == "completed"


def test_home_peak_and_persistent_motion_block_submission(rig, monkeypatch):
    with pytest.raises(RuntimeError, match="joint 6"):
        rig.run([frame(0, dq=[0]*5 + [.0071, 0])])
    ticks = iter(range(0, 250_000_000, 20_000_000))
    monkeypatch.setattr(home.time, "monotonic_ns", lambda: next(ticks))
    with pytest.raises(RuntimeError, match="not stationary"):
        rig.run([frame(i, dq=[0]*5 + [.005328, 0]) for i in range(10)])
    rig.robot.move.assert_not_called()


@pytest.mark.parametrize("angle", [0, math.pi/4, math.pi/2, math.pi/2 + .0051, math.pi/2 + .0088])
def test_window_close_home_only_local_return(rig, angle):
    # 0.2 mrad in 20 ms, within the Home angular speed limit.
    states = iter([frame(i, angle) for i in range(4)] +
                  [frame(i, math.pi/2 + .0086) for i in range(4, 8)])

    type(rig.robot).state = property(lambda _: next(states))
    def run():
        home.run_home(rig.sdk, rig.robot, Limits.lab_task("window_close"), home.LAB_TASK_START,
                      lambda e, **kw: rig.events.append(e))
    if angle < math.pi/2:
        with pytest.raises(RuntimeError, match="within 5 degrees"):
            run()
        rig.robot.move.assert_not_called()
    else:
        run()
        assert rig.events[-1] == ("already_home" if angle <= math.pi/2 + math.radians(.5) else "completed")
    rig.sdk.Affine.assert_called_once_with(translation=home.HOME, quaternion=(0, 0, 2**-.5, 2**-.5))


@pytest.mark.parametrize("task", cli.HOME_TASKS)
def test_shared_lab_motion_profile(task, capsys):
    assert cli.main(["--task", task]) == 0
    data = json.loads(capsys.readouterr().out)
    assert data["dynamics_factors"] == [.05] * 3
    assert data["route"] == dict(wrist_factor=.05, wrist_path_tolerance_deg=.5, measured_j1_j6_limit_rad_s=.5,
                                 measured_j7_limit_rad_s=2., wrist_angular_limit_rad_s=2.,
                                 max_angular_speed_rad_s=.016, home_tolerance_m=.003,
                                 home_tolerance_rad=math.radians(.5), start_orientation_limit_deg=5,
                                 workspace_min_base_m=[.235, -.238, .089],
                                 workspace_max_base_m=[.735, .162, .449])


def test_zero_wrapper_lab_profile(capsys):
    cmd = [str(ROOT / "scripts/panda_wrist_zero")]
    info = json.loads(subprocess.check_output(cmd))
    assert info["wrist_zero"] and info["target_xyzw"] == [0, 0, 0, 1]
    assert info["execution_disabled"] and not info["controller_startup"] and not info["gripper_commands"]
    route = info["route"]
    assert route["wrist_factor"] == home.LAB_REACH_FACTOR == .05
    assert route["wrist_angular_limit_rad_s"] == route["measured_j7_limit_rad_s"] == 2.
    assert route["max_angular_speed_rad_s"] == .016 and route["measured_j1_j6_limit_rad_s"] == .5
    assert subprocess.run(cmd + ["--execute-direct"]).returncode == 2
    assert cli.main(["--task","button"]) == 0
    forward = json.loads(capsys.readouterr().out)
    assert forward["route"] == route and not forward["wrist_zero"]
    with pytest.raises(SystemExit):
        cli.main(["--task", "hammer", "--wrist-zero"])
    with pytest.raises(SystemExit):
        cli.main(["--task", "button", "--wrist-zero", "--prepare-controller"])


@pytest.mark.parametrize("recovered", [True, False, None])
def test_reviewed_start_reuses_recovered_robot_for_home(rig, monkeypatch, tmp_path, recovered):
    from contextlib import nullcontext
    monkeypatch.setattr(cli.sys.stdin, "isatty", lambda: True)
    monkeypatch.setenv("PANDA_ROBOT_ADDRESS", "mock")
    monkeypatch.setattr(cli, "XYZ_SOCKET", tmp_path / "controller.sock")
    check = Mock(return_value={"matches_target_python_abi_and_versions": True})
    monkeypatch.setattr("panda_deployment.franky_motion.check_sdk", check)
    monkeypatch.setattr(cli, "check_sdk", check)
    monkeypatch.setitem(cli.sys.modules, "franky", rig.sdk)
    install = Mock(side_effect=RuntimeError("brake mismatch") if recovered is None else None)
    monkeypatch.setattr("panda_deployment.franky_sdk.install_brake", install)
    rig.sdk.RobotState = frame(0)
    waypoint_mock(rig.sdk)
    rig.robot.state = frame(0)
    rig.robot.recover_from_errors.return_value = recovered
    monitor = Mock()
    monkeypatch.setattr(cli, "gripper_guard", lambda *a, **kw: nullcontext(monitor))
    rig.sdk.Robot = Mock(return_value=rig.robot)
    rig.sdk.RealtimeConfig = SimpleNamespace(Enforce="enforce")
    home_move = Mock()
    monkeypatch.setattr(cli, "run_home", home_move)
    args = ["--task", "reach", "--prepare-controller", "--reviewed-home",
            "--confirm-fci-and-collision-settings", "--auto-init"]
    if recovered is None:
        with pytest.raises(RuntimeError, match="brake mismatch"):
            cli.main(args)
        check.assert_called_once()
        rig.sdk.Robot.assert_not_called()
        home_move.assert_not_called()
        return
    if recovered:
        assert cli.main(args) == 0
        home_move.assert_called_once()
        assert home_move.call_args.args[1] is rig.robot
        assert home_move.call_args.kwargs["monitor"] is monitor
    else:
        with pytest.raises(RuntimeError, match="recovery failed"):
            cli.main(args)
        home_move.assert_not_called()
    check.assert_called_once()
    install.assert_called_once()
    rig.sdk.Robot.assert_called_once()
    rig.robot.recover_from_errors.assert_called_once_with()
