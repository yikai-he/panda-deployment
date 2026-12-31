"""Reach contract, Home and reversal checks with synthetic data only."""
import json
import math
import time
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

from offline_experiments.motion import ActiveTargetError, check_motion_envelope, task_target_speed_m_s

from panda_deployment.controller import validate_lab_start
from panda_deployment.gripper import ROBOTIQ_MAX_AGE_NS
from panda_deployment import franky_motion as fm
from panda_deployment.lab_tasks import TASKS
from panda_deployment.control_protocol import ActionPreview, LAB_REACH_TASK, REACH_TASK, decode, encode
from panda_deployment.diagnostics import EpisodeDiagnostics, configuration_summary
from panda_deployment.lab_policy import reach_environment, verify_artifact_contract
from panda_deployment.action_adapter import check_lab_reach_frames, task_control
from scripts import panda_hardware_controller as hc

from helpers.cartesian import frame
from helpers.hardware import reach_submission_fixture
from helpers.limits import BASE, APPROVED, load

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "configs/policy_reach_lab.example.yaml"


def test_closed_pad_midpoint_home_and_target():
    config = yaml.safe_load(CONFIG.read_text())
    check_lab_reach_frames(config)
    config["robot_state"]["tcp_offset_ee_m"] = [0, 0, -.0792245]
    with pytest.raises(ValueError, match="pad midpoint"):
        check_lab_reach_frames(config)
    adapter = hc.load_preview_adapter(CONFIG)
    q = (0, 0, 0, 1)
    assert adapter.tcp_position_base(fm.LAB_HOME_EE, q) == pytest.approx((.435, -.038, .07486837))
    target = adapter.preview([0, 0, 1, 1], seed_tcp_world_m=(.038, .595, .07486837),
                             commanded_orientation=q)
    assert target.candidate_target_base_m == pytest.approx((.435, -.038, .09486837))
    assert target.candidate_ee_target_base_m == pytest.approx((.435, -.038, .169))


def test_reach_wire_and_measured_target():
    assert task_control(REACH_TASK).xyz_scale_m == .1
    adapter = hc.load_preview_adapter(CONFIG)
    assert adapter.control.period_ns == 125_000_000
    _, controller, anchor = reach_submission_fixture()
    controller.status = "moving"
    request = ActionPreview(controller.session_id, 2, '0'*32, [1, 1, 1, 1], True, True, LAB_REACH_TASK)
    assert decode(encode(request)) == request
    recent = [(2, time.monotonic_ns(), anchor)]
    def submit(r):
        return hc.submit_xyz_action(controller, adapter, r, recent, 1, lambda: False)
    assert submit(replace(request, policy_task=REACH_TASK))[0]["rejection_reason"] == "policy_task_mismatch"
    assert submit(replace(request, action=[1, 1, 1, -1]))[1] is None
    controller.submit.assert_not_called()
    reply, candidate = submit(request)
    assert candidate.delta_policy_world_m == pytest.approx((.02, .02, .02))
    assert candidate.candidate_robotiq_rpr == 255
    x, y, z = controller.measurement.ee_position_base_m
    assert reply["target_ee_position_base_m"] == pytest.approx([x+.02, y-.02, z+.02])


def test_old_checkpoint_cannot_be_relabelled(tmp_path):
    # Keep the legacy schema check runnable without a private checkpoint.
    contract = dict(
        schema=1, robot="Franka Panda", gripper="Robotiq 2F-85", simulator="ManiSkill-PhysX",
        task=REACH_TASK, object_variant="red-cube", object_model="40mm-box-50g",
        reward="reach-v3-tanh-success", reference="measured", action_scale=.1,
        observation="world-pad-midpoint-m,width/0.085,obj1-xyz-xyzw,zero7,previous18,goal3",
        action="world-xyz-delta,absolute-gripper-minus-open-plus-close",
        control_freq=8, sim_freq=96, horizon=200, workspace=[[-.5, .35, .019], [.5, 1., .5]],
        fixed_palm_wxyz=[0, 1, 0, 0], benchmark="tcp-xyz<=50mm",
    )
    manifests = [dict(format="panda-sac-npz-v1", inference="tanh_mean", policy_hz=8,
                      controller="maniskill-pad-delta", source_contract=contract,
                      environment=reach_environment(contract))]
    path = ROOT / "artifacts/panda-reach-red-cube-1040384/manifest.json"
    if path.is_file():
        manifests.append(json.loads(path.read_text()))
    for manifest in manifests:
        assert verify_artifact_contract(manifest) == REACH_TASK
        manifest["environment"].update(task=LAB_REACH_TASK, action_scale=.02)
        with pytest.raises(ValueError, match="disagrees with its source contract"):
            verify_artifact_contract(manifest)
    cfg = yaml.safe_load(CONFIG.read_text())
    cfg["robot_state"]["tcp_offset_ee_m"] = [0, 0, .099]
    bad = tmp_path / "bad.yaml"
    bad.write_text(yaml.safe_dump(cfg))
    with pytest.raises(ValueError, match="pad midpoint"):
        hc.load_preview_adapter(bad)


def test_separate_velocity_supervision(tmp_path):
    site = dict(BASE, approved_dynamics=APPROVED)
    old = load(tmp_path, site)
    new = load(tmp_path, dict(site, measured_ee_speed_limit_m_s=.004))
    assert old.max_speed == .010 and new.max_speed == .004
    assert new.dynamics.factors == old.dynamics.factors
    assert task_target_speed_m_s(new) == task_target_speed_m_s(old)
    assert configuration_summary(new, "action-task")["measured_ee_speed_limit_m_s"] == .004
    sample = SimpleNamespace(ee_position_base_m=(.5, .5, .5), current_errors=(), robot_mode="Idle",
                             estimated_cartesian_velocity_base=SimpleNamespace(linear_m_s=(.003,.003,0)))
    fm.check_motion_safety(sample, frame(1), old)
    with pytest.raises(RuntimeError, match="linear speed"):
        fm.check_motion_safety(sample, frame(1), new)
    for bad in [None, 0, True, float("inf")]:
        with pytest.raises(ValueError, match="measured_ee_speed_limit"):
            load(tmp_path, dict(site, measured_ee_speed_limit_m_s=bad))


def test_start_requires_reviewed_workspace_and_gripper_without_rest_gate(rig):
    with pytest.raises(ValueError, match="outside task"):
        validate_lab_start(rig.limits)
    limits = replace(rig.limits, workspace_min=(.2,-.5,.1))
    with pytest.raises(ValueError, match="measured_ee_speed"):
        validate_lab_start(limits)
    limits = replace(limits, measured_ee_speed_limit_m_s=.01)
    robot = SimpleNamespace(state=frame(0, angle=0), poll_motion=Mock(return_value=True))
    ctrl = hc.Controller(rig.sdk, robot, limits, Mock(), mode=hc.ExecutionMode.TASK)
    ctrl.read()
    robot.state = frame(1, angle=0)
    ctrl.read()
    assert ctrl.arm(policy=LAB_REACH_TASK) == "lab_reach_gripper_not_closed"
    ctrl.gripper_sample = dict(host_observed_monotonic_ns=time.monotonic_ns(), registers=dict(gACT=1, gSTA=3, gFLT=0, gGTO=1, gOBJ=3, gPR=255, gPO=255))
    ctrl.raw.O_ddP_EE_c[0] = .01
    assert ctrl._admission_issue(LAB_REACH_TASK) is None
    ctrl.raw.O_ddP_EE_c[0] = 0.
    ctrl.raw.F_T_EE = [0]*16
    assert "F_T_EE" in ctrl.arm(policy=LAB_REACH_TASK)
    robot.state = frame(2, angle=0)
    ctrl.read()
    assert ctrl.arm(policy=LAB_REACH_TASK) is None


def test_offline_envelope_reports_reversal_at_target_limit(tmp_path):
    limits = load(tmp_path, dict(BASE, approved_dynamics=APPROVED,
                                position_limits=dict(BASE["position_limits"], target_error_limit_m=.045)))
    d = EpisodeDiagnostics()
    d.begin("s", 1, "action-task", LAB_REACH_TASK, 2, (.5,)*3)
    for i in [1,-1]:
        d.reach_request = SimpleNamespace(candidate=SimpleNamespace(delta_policy_world_m=(i*.02,)*3))
        d.accept(1, True)
    assert d.reversal_count == 1
    target = (.5+.048654, .5, .5)
    sample = SimpleNamespace(ee_position_base_m=(.5,)*3)
    d.reversal_sample(.048654)
    assert d.reversal_peak_m > limits.target_error_limit_m
    with pytest.raises(ActiveTargetError):
        check_motion_envelope(sample, sample, target, limits, stream=True)


def test_lab_contract_is_bound_to_physical_layout():
    palm = [0, -.3826834323650898, .9238795325112867, 0]
    home = dict(id="sim-pad-tip70-v3", ee_base=[.435,-.038,.1679745], ee_xyzw=[0,0,0,1],
                tcp=[.435,-.038,.07486837], palm_world_wxyz=palm)
    control = dict(sim_freq=200, control_freq=8, scale=.02, horizon=200, reference="measured")
    contract = dict(schema="lab-v3", physical_contract="lab-v3-tip70-pad-5", task="reach",
                    layout=dict(home=home, control=control, layouts=dict(reach=dict(radius=.05)),
                                gripper_mode=dict(reach="fixed_closed")),
                    home=home["id"], palm_world_wxyz=palm, robot="Panda+Robotiq-2F85",
                    simulator="ManiSkill-PhysX", observation_dim=39, action_dim=4,
                    reference="measured", action_scale=.02, control_freq=8, sim_freq=200, substeps=25,
                    horizon=200, normalization="none", policy_tcp="pad-midpoint", task_tcp="pad-midpoint",
                    policy_tcp_parent="robotiq_arg2f_base_link", policy_tcp_offset_m=None, offset_update="each_decision",
                    dynamic_compensation=False, observation="lab-world-18,previous18,goal3",
                    frame="world-pad-xyz,width/0.085,obj1-xyz-xyzw,obj2-xyz-xyzw",
                    action="normalized-world-delta-masked-gripper-v1", gripper_mode="fixed_closed",
                    action_mask=[1,1,1,0], fixed_action=[0,0,0,1])
    assert reach_environment(contract)["task"] == LAB_REACH_TASK
    for change in (dict(policy_tcp="fixed-open"), dict(task_tcp="fixed-open"),
                   dict(gripper_mode="fixed_open", fixed_action=[0,0,0,1]),
                   dict(physical_contract="lab-v3-ma-cartesian-1"), dict(offset_update="fixed"),
                   dict(action_scale=.1), dict(control_freq=20), dict(schema="lab-v2"),
                   dict(fixed_action=[0,0,0,-1]), dict(policy_tcp_offset_m=[0,0,.099])):
        with pytest.raises(ValueError):
            reach_environment(dict(contract, **change))


def test_reversal_probe_flags_incompatible_limits(rig):
    from offline_experiments.phase6c.check_reach import assess
    v, a, j = rig.limits.dynamics.planner_axis_limits
    rows = [dict(case=f"{kind}{i}", axis_v=v, axis_a=a, axis_j=j, peak_v=.009,
                 hold_ms=2400, peak_gap_mm=48.654 if kind=="reverse" else 34.64)
            for i in range(1,9) for kind in ("diag", "reverse")]
    result = assess(replace(rig.limits, target_error_limit_m=.045), rows)
    assert result["target_margin_mm"] == pytest.approx(-3.654)
    assert set(result["conflicts"]) == {"home_outside_task_workspace", "implicit_measured_speed_limit",
                                        "active_target_error", "finite_last_target_exceeds_stop_wait"}
    with pytest.raises(ValueError):
        assess(rig.limits, rows[:-1])


@pytest.mark.parametrize("task", list(hc.LAB_POLICY_IDS))
@pytest.mark.parametrize("measured,commanded,rotation,cmd_rotation,allowed", [
    (.00196, .00299, 0., 0., True), (.0031, 0., 0., 0., True), (0., .0031, 0., 0., True),
    (.001289, 0., .003168, 0., True), (0., 0., .005, .005, True),
    (0., 0., math.radians(.5), math.radians(.5), True),
    (0., 0., -math.pi/4, -math.pi/4, False),
    (0., 0., math.radians(.501), 0., True), (0., 0., 0., math.radians(.501), True),
])
def test_lab_start_pose_tolerance(rig, task, measured, commanded, rotation, cmd_rotation, allowed):
    from panda_deployment.cartesian_home import MA_START
    from panda_deployment.lab_tasks import DYNAMIC_POLICIES

    assert MA_START.home_tolerance_m == .001
    angle = {"window_open": 1.5707963267948966, "window_close": 1.5707963267948966}.get(task, 0.)
    limits = replace(rig.limits, workspace_min=(.2,-.5,.1), measured_ee_speed_limit_m_s=.01)
    robot = SimpleNamespace(poll_motion=Mock(return_value=True))
    ctrl = hc.Controller(rig.sdk, robot, limits, Mock(), mode=hc.ExecutionMode.TASK)
    for i in range(2):
        robot.state = frame(i, angle + rotation, measured,
                            O_T_EE_c=frame(i, angle + cmd_rotation, commanded).O_T_EE)
        ctrl.read()
    policy = hc.LAB_POLICY_IDS[task]
    pos = 0 if policy in DYNAMIC_POLICIES else 255
    ctrl.gripper_sample = dict(host_observed_monotonic_ns=time.monotonic_ns(),
                               registers=dict(gACT=1, gSTA=3, gFLT=0, gGTO=1, gOBJ=3, gPR=pos, gPO=pos))
    if task == "push_cube":
        assert ctrl.arm(policy=policy) == "lab_task_required"
        robot.poll_motion.assert_not_called()
    else:
        assert ctrl.arm(policy=policy) == (None if allowed else "lab_reach_not_at_home")


def test_admission_checks_start_not_reset_corridor(rig):
    limits = replace(rig.limits, workspace_min=(.43,-.04,.145), measured_ee_speed_limit_m_s=.01)
    validate_lab_start(limits)
    with pytest.raises(ValueError, match="tracking"):
        validate_lab_start(replace(limits, tracking_error_limit_m=.0005))


@pytest.mark.parametrize("dx,angle,change,reason", [
    (.0031, 0, 0, "lab_reach_gripper_not_closed"),
    (0, math.radians(.501), 0, "lab_reach_gripper_not_closed"),
    (0, 0, .0005, "lab_reach_gripper_not_closed"),
])
def test_route_free_start_still_checks_pose(rig, dx, angle, change, reason):
    limits = replace(rig.limits, workspace_min=(.2,-.5,.1), measured_ee_speed_limit_m_s=.01)
    robot = SimpleNamespace(state=frame(0, angle, dx), poll_motion=Mock(return_value=True))
    ctrl = hc.Controller(rig.sdk, robot, limits, Mock(), mode=hc.ExecutionMode.TASK)
    ctrl.read()
    robot.state = frame(1, angle + change, dx)
    ctrl.read()
    assert reason in ctrl.arm(policy=LAB_REACH_TASK)

@pytest.mark.parametrize("change", [
    {"gPR": 0, "gPO": 3}, {"gGTO": 0}, {"gPO": 229}, {"gOBJ": 0},
    {"gOBJ": 2}, {"gOBJ": 1}, {"gFLT": 80}, {"gSTA": 1}, {"gACT": 0},
])
def test_closed_feedback_requires_fresh_no_contact_endpoint(change):
    now = time.monotonic_ns()
    regs = dict(gACT=1, gSTA=3, gFLT=0, gGTO=1, gOBJ=3, gPR=255, gPO=252)
    sample = dict(host_observed_monotonic_ns=now, registers=regs)
    assert hc.lab_closed(sample, now)
    assert not hc.lab_closed(sample, now + ROBOTIQ_MAX_AGE_NS + 1)
    regs.update(change)
    assert not hc.lab_closed(sample, now)


def test_dynamic_tasks_require_open_feedback_and_correct_wrist(rig):
    from panda_deployment.lab_tasks import LAB_POLICY_IDS, HAMMER_POLICY

    limits = replace(rig.limits, workspace_min=(.2,-.5,.1), measured_ee_speed_limit_m_s=.01)
    robot = SimpleNamespace(state=frame(0, angle=0), poll_motion=Mock(return_value=True))
    ctrl = hc.Controller(rig.sdk, robot, limits, Mock(), mode=hc.ExecutionMode.TASK)
    ctrl.read()
    robot.state = frame(1, angle=0)
    ctrl.read()
    ctrl.gripper_sample = dict(host_observed_monotonic_ns=time.monotonic_ns(),
                               registers=dict(gACT=1, gSTA=3, gFLT=0, gGTO=1, gOBJ=3, gPR=255, gPO=255))
    for task in ("push_cuboid", "hammer"):
        assert ctrl.arm(policy=LAB_POLICY_IDS[task]) == "dynamic_start_requires_open_gripper"
    ctrl.gripper_sample["registers"].update(gPR=0, gPO=0)
    assert ctrl.arm(policy=LAB_POLICY_IDS["window_close"]) == "lab_reach_not_at_home"
    assert ctrl.arm(policy=LAB_POLICY_IDS["button"]) == "lab_reach_gripper_not_closed"
    assert ctrl.status == "disarmed"
    assert ctrl.arm(policy=HAMMER_POLICY) is None


@pytest.mark.parametrize("task", TASKS)
@pytest.mark.parametrize("stream,degrees,allowed", [
    (True, 1.5, True), (True, 3., True), (True, 3.001, False), (False, 1.5, False),
])
def test_offline_envelope_stream_orientation(task, stream, degrees, allowed):
    limits = fm.Limits.lab_task(task)
    def pose(deg):
        half = math.radians(deg) / 2
        return SimpleNamespace(ee_position_base_m=fm.LAB_HOME_EE,
                               ee_quaternion_base_xyzw=(math.sin(half), 0., 0., math.cos(half)))
    args = pose(10 + degrees), pose(10), fm.LAB_HOME_EE, limits
    if allowed:
        assert check_motion_envelope(*args, stream=stream) == 0.
    else:
        bound = 3 if stream else 1
        with pytest.raises(ValueError, match=rf"orientation deviation from start {degrees:.6f} deg exceeds {bound} deg"):
            check_motion_envelope(*args, stream=stream)


@pytest.mark.parametrize("mode,policy", [
    (hc.ExecutionMode.TASK, None), (hc.ExecutionMode.TASK, REACH_TASK),
    (hc.ExecutionMode.TASK, "unknown"), (hc.ExecutionMode.TASK, hc.PUSH_TASK),
    (hc.ExecutionMode.STATE_ONLY, LAB_REACH_TASK), (hc.ExecutionMode.PREVIEW, LAB_REACH_TASK),
])
def test_retired_policies_and_read_only_modes_cannot_arm(mode, policy):
    robot = Mock()
    ctrl = hc.Controller(Mock(), robot, fm.Limits.lab_task("reach"), Mock(), mode=mode)
    assert ctrl._admission_issue(policy) == "lab_task_required"
    assert ctrl.arm(policy=policy) == "lab_task_required"
    assert ctrl.status == "disarmed"
    assert not robot.mock_calls


def test_lab_first_submission_with_contact_speed_and_tracking_warnings(rig):
    from panda_deployment.control_protocol import COMMAND_TTL_NS, RobotCommand

    robot = rig.robot
    robot.poll_motion.return_value = True
    ctrl = hc.Controller(rig.sdk, robot, fm.Limits.lab_reach(), Mock(), mode=hc.ExecutionMode.TASK)
    ctrl.gripper_sample = dict(host_observed_monotonic_ns=time.monotonic_ns(),
                               registers=dict(gACT=1, gSTA=3, gFLT=0, gGTO=1, gOBJ=3, gPR=255, gPO=255))
    for i in range(4):
        # 2 mm / 20 ms, 46 mm commanded offset. Stationarity feedback stays independent.
        robot.state = frame(i, angle=0, dx=.002*i, O_T_EE_c=frame(i, 0, .002*i+.046).O_T_EE)
        robot.state.cartesian_contact[2] = 1
        ctrl.read()
        if i == 1:
            ctrl.raw.cartesian_collision[2] = 1
            assert "cartesian_collision" in ctrl.arm(policy=LAB_REACH_TASK)
            robot.move.assert_not_called()
            ctrl.raw.cartesian_collision[2] = 0
            assert ctrl.arm(policy=LAB_REACH_TASK) is None
        elif i > 1:
            ctrl.supervise()
    assert {"speed_over_limit_m_s", "tracking_over_limit_m", "cartesian_contact"} <= set(ctrl.diagnostics.warnings.stats)
    target = (.45, *fm.LAB_HOME_EE[1:])
    cmd = RobotCommand(ctrl.session_id, 1, time.time_ns(), COMMAND_TTL_NS, target, (0., 0., 0., 1.))
    receipt = ctrl.submit(cmd, lambda: False, policy_task=LAB_REACH_TASK)
    assert receipt.accepted, receipt.reason
    robot.move.assert_called_once()
