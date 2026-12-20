"""Reach contract, Home and reversal checks with synthetic data only."""
import json
import time
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

from panda_deployment import franky_motion as fm
from panda_deployment.control_protocol import ActionPreview, LAB_REACH_TASK, REACH_TASK, decode, encode
from panda_deployment.diagnostics import EpisodeDiagnostics, configuration_summary
from panda_deployment.policy import task_control, verify_artifact_contract
from scripts import panda_hardware_controller as hc
from test_cartesian_home import frame, rig
from test_controller_configuration import BASE, APPROVED, load
from test_franky_backend_ros import reach_submission_fixture

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "configs/policy_reach_lab_v3.example.yaml"


def test_reach_wire_and_measured_target():
    assert task_control(REACH_TASK).xyz_scale_m == .1
    adapter = hc.load_preview_adapter(CONFIG)
    assert adapter.control.period_ns == 125_000_000
    _, controller, anchor = reach_submission_fixture()
    controller.status = "moving"
    request = ActionPreview(controller.session_id, 2, '0'*32, [1, 1, 1, -1], True, True, LAB_REACH_TASK)
    assert decode(encode(request)) == request
    recent = [(2, time.monotonic_ns(), anchor)]
    def submit(r):
        return hc.submit_xyz_action(controller, adapter, r, recent, 1, lambda: False)
    assert submit(replace(request, policy_task=REACH_TASK))[0]["rejection_reason"] == "policy_task_mismatch"
    assert submit(replace(request, action=[1, 1, 1, 1]))[1] is None
    controller.submit.assert_not_called()
    reply, candidate = submit(request)
    assert candidate.delta_policy_world_m == pytest.approx((.02, .02, .02))
    assert candidate.candidate_robotiq_rpr == 0
    x, y, z = controller.measurement.ee_position_base_m
    assert reply["target_ee_position_base_m"] == pytest.approx([x+.02, y-.02, z+.02])


def test_old_checkpoint_cannot_be_relabelled(tmp_path):
    m = json.loads((ROOT / "artifacts/panda-reach-red-cube-1040384/manifest.json").read_text())
    assert verify_artifact_contract(m) == REACH_TASK
    m["environment"].update(task=LAB_REACH_TASK, action_scale=.02)
    with pytest.raises(ValueError):
        verify_artifact_contract(m)
    cfg = yaml.safe_load(CONFIG.read_text())
    cfg["robot_state"]["tcp_offset_ee_m"] = [0, 0, .099]
    bad = tmp_path / "bad.yaml"
    bad.write_text(yaml.safe_dump(cfg))
    with pytest.raises(ValueError, match="virtual TCP"):
        hc.load_preview_adapter(bad)


def test_separate_velocity_supervision(tmp_path):
    site = dict(BASE, approved_dynamics=APPROVED)
    old = load(tmp_path, site)
    new = load(tmp_path, dict(site, measured_ee_speed_limit_m_s=.004))
    assert old.max_speed == .010 and new.max_speed == .004
    assert new.dynamics.factors == old.dynamics.factors
    assert new.task_target_speed_m_s == old.task_target_speed_m_s
    assert configuration_summary(new, "action-task")["measured_ee_speed_limit_m_s"] == .004
    sample = SimpleNamespace(ee_position_base_m=(.5, .5, .5), current_errors=(), robot_mode="Idle",
                             estimated_cartesian_velocity_base=SimpleNamespace(linear_m_s=(.003,.003,0)))
    fm.check_motion_safety(sample, frame(1), old)
    with pytest.raises(RuntimeError, match="linear speed"):
        fm.check_motion_safety(sample, frame(1), new)
    for bad in [None, 0, True, float("inf")]:
        with pytest.raises(ValueError, match="measured_ee_speed_limit"):
            load(tmp_path, dict(site, measured_ee_speed_limit_m_s=bad))


def test_start_requires_reviewed_task_workspace_and_rest(rig):
    with pytest.raises(ValueError, match="outside task"):
        hc.validate_lab_start(rig.limits)
    limits = replace(rig.limits, workspace_min=(.2,-.5,.1))
    with pytest.raises(ValueError, match="measured_ee_speed"):
        hc.validate_lab_start(limits)
    limits = replace(limits, measured_ee_speed_limit_m_s=.01)
    robot = SimpleNamespace(state=frame(0, angle=0), poll_motion=Mock(return_value=True))
    ctrl = hc.Controller(rig.sdk, robot, limits, Mock(), mode=hc.ExecutionMode.TASK)
    ctrl.read()
    robot.state = frame(1, angle=0)
    ctrl.read()
    assert ctrl.arm(policy=LAB_REACH_TASK) == "lab_reach_gripper_not_open"
    ctrl.gripper_sample = dict(host_observed_monotonic_ns=time.monotonic_ns(), registers={"gPO": 0})
    ctrl.raw.O_ddP_EE_c[0] = .01
    assert ctrl.arm(policy=LAB_REACH_TASK) == "lab_reach_not_stationary"
    ctrl.raw.O_ddP_EE_c[0] = 0.
    ctrl.raw.F_T_EE = [0]*16
    assert "F_T_EE" in ctrl.arm(policy=LAB_REACH_TASK)
    robot.state = frame(2, angle=0)
    ctrl.read()
    assert ctrl.arm(policy=LAB_REACH_TASK) is None


def test_reversal_still_stops_at_target_limit(tmp_path):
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
    with pytest.raises(fm.ActiveTargetError):
        fm.check_motion_envelope(sample, sample, target, limits, stream=True)


def test_lab_contract_is_bound_to_physical_layout():
    from panda_deployment.policy import reach_environment
    palm = [0, -.3826834323650898, .9238795325112867, 0]
    home = dict(id="ma-cartesian-open-070", ee_base=[.435,-.038,.149], ee_xyzw=[0,0,0,1],
                tcp=[.435,-.038,.0697755], palm_world_wxyz=palm)
    control = dict(sim_freq=200, control_freq=8, scale=.02, horizon=200, reference="measured")
    contract = dict(schema="lab-v3", physical_contract="lab-v3-ma-cartesian-1", task="reach",
                    layout=dict(home=home, control=control, layouts=dict(reach=dict(radius=.035)),
                                gripper_mode=dict(reach="fixed_open")),
                    home=home["id"], palm_world_wxyz=palm, robot="Panda+Robotiq-2F85",
                    simulator="ManiSkill-PhysX", observation_dim=39, action_dim=4,
                    reference="measured", action_scale=.02, control_freq=8, sim_freq=200, substeps=25,
                    horizon=200, normalization="none", policy_tcp="fixed-open", task_tcp="fixed-open",
                    policy_tcp_parent="robotiq_arg2f_base_link", policy_tcp_offset_m=[0,0,.130324],
                    dynamic_compensation=False, observation="lab-world-18,previous18,goal3",
                    frame="world-virtual-xyz,width/0.085,obj1-xyz-xyzw,obj2-xyz-xyzw",
                    action="normalized-world-delta-masked-gripper-v1", gripper_mode="fixed_open",
                    action_mask=[1,1,1,0], fixed_action=[0,0,0,-1])
    assert reach_environment(contract)["task"] == LAB_REACH_TASK
    for change in (dict(action_scale=.1), dict(control_freq=20), dict(schema="lab-v2"),
                   dict(fixed_action=[0,0,0,1]), dict(policy_tcp_offset_m=[0,0,.099])):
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


def test_admission_checks_start_not_reset_corridor(rig):
    limits = replace(rig.limits, workspace_min=(.43,-.04,.145), measured_ee_speed_limit_m_s=.01)
    hc.validate_lab_start(limits)
    with pytest.raises(ValueError, match="tracking"):
        hc.validate_lab_start(replace(limits, tracking_error_limit_m=.0005))


@pytest.mark.parametrize("dx,angle,change,reason", [
    (.0011, 0, 0, "lab_reach_not_at_home"),
    (0, .0021, 0, "lab_reach_not_at_home"),
    (0, 0, .0005, "angular speed"),
])
def test_route_free_start_still_checks_pose(rig, dx, angle, change, reason):
    limits = replace(rig.limits, workspace_min=(.2,-.5,.1), measured_ee_speed_limit_m_s=.01)
    robot = SimpleNamespace(state=frame(0, angle, dx), poll_motion=Mock(return_value=True))
    ctrl = hc.Controller(rig.sdk, robot, limits, Mock(), mode=hc.ExecutionMode.TASK)
    ctrl.read()
    robot.state = frame(1, angle + change, dx)
    ctrl.read()
    assert reason in ctrl.arm(policy=LAB_REACH_TASK)
