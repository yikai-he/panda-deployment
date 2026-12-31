"""Offline Phase 4 compatibility checks against pre-refactor values and validator requests."""
import hashlib
import json
import math
from dataclasses import FrozenInstanceError
from pathlib import Path
from unittest.mock import Mock, call

import pytest

from maintenance import episode_reset as er
from panda_deployment import franky_motion as fm
from panda_deployment.diagnostics import EpisodeDiagnostics

from helpers.limits import APPROVED, BASE, equal_positions, load

LEGACY_FACTORS = (0.001698089027028311, 0.0011102889792108188, 2.2205779584216377e-05)
APPROVED_FACTORS = (0.008490445135141555, 0.009021097956087904, 0.0003469653060033809)


@pytest.mark.parametrize("config,source,norms,factors,increment", [
    (BASE, "legacy", (.005, .025, .25), LEGACY_FACTORS, .00014433756729740645),
    (dict(BASE, max_speed_m_s=.004, max_acceleration_m_s2=.012, max_jerk_m_s3=.125),
     "legacy", (.004, .012, .125),
     (.0013584712216226488, .000532938710021193, 1.1102889792108188e-05), .00011547005383792517),
    (dict(BASE, safety=dict(BASE, approved_dynamics=APPROVED)), "approved_dynamics",
     (.010, .025, .25), APPROVED_FACTORS, .0002886751345948129),
    (dict(BASE, approved_dynamics=APPROVED), "first_move",
     (.005, .025, .25), LEGACY_FACTORS, .00014433756729740645),
])
def test_resolved_motion(tmp_path, config, source, norms, factors, increment):
    limits = load(tmp_path, config, first_move=source == "first_move",
                  require_approved_dynamics=source == "approved_dynamics")
    d = limits.dynamics
    assert (d.velocity_m_s, d.acceleration_m_s2, d.jerk_m_s3) == norms
    assert (d.source, d.factors) == (source, factors)
    assert limits.dynamics_profile == (source, *norms[1:])
    assert fm.measured_velocity_limit_m_s(limits) == norms[0]
    assert limits.push_increment_m(50_000_000) == increment
    assert d.reference == ((.68, 1.6, 416.) if source == "approved_dynamics" else (1.7, 13., 6500.))
    sdk = Mock()
    target, q = (.25, .125, .5), (0., 0., 0., 1.)
    for hold in (False, True):
        sdk.reset_mock()
        fm.make_motion(sdk, target, q, limits, hold=hold)
        assert sdk.mock_calls == [
            call.Affine(translation=target, quaternion=q), call.RelativeDynamicsFactor(*factors),
            call.CartesianMotion(sdk.Affine.return_value, sdk.ReferenceType.Absolute,
                                 relative_dynamics_factor=sdk.RelativeDynamicsFactor.return_value,
                                 return_when_finished=not hold),
        ]


def test_independent_positions(tmp_path):
    roles = dict(zip(fm.POSITION_FIELDS, (.01, .012, .02, .014, .016, .018)))
    limits = load(tmp_path, dict(BASE, position_limits=roles))
    for field, value in roles.items():
        assert getattr(limits, field) == value
    assert fm.translation_budget_m(limits) == .02
    assert limits.reset_segment_limit_m == .01
    assert limits.dynamics_factors == LEGACY_FACTORS
    assert fm.measured_velocity_limit_m_s(limits) == .005
    origin = (.25, .125, .5)
    target = (.265, .125, .5)
    fm.check_translation(origin, origin, target, limits)
    with pytest.raises(ValueError, match="target_step_limit"):
        fm.check_translation(origin, origin, target, limits, authorized_start=origin)
    with pytest.raises(FrozenInstanceError):
        limits.dynamics.velocity_m_s = 1
    with pytest.raises(FrozenInstanceError):
        limits.target_error_limit_m = 1


@pytest.mark.parametrize("field", list(APPROVED))
def test_partial_approval_never_falls_back(tmp_path, field):
    profile = APPROVED.copy()
    del profile[field]
    with pytest.raises(ValueError) as caught:
        load(tmp_path, dict(BASE, approved_dynamics=profile))
    assert str(caught.value) == f"approved_dynamics.{field} must be a finite number"


@pytest.mark.parametrize("value,message", [
    (float("nan"), "must be a finite number"), (float("inf"), "must be a finite number"),
    (True, "must be a finite number"), (-.01, "must be positive"), (0., "must be positive"),
])
def test_invalid_velocity(tmp_path, value, message):
    with pytest.raises(ValueError) as caught:
        load(tmp_path, dict(BASE, approved_dynamics=dict(APPROVED, max_speed_m_s=value)))
    assert str(caught.value) == "approved_dynamics.max_speed_m_s " + message


def test_required_fields_and_validation_order(tmp_path):
    with pytest.raises(ValueError, match="position_limits"):
        load(tmp_path, {k: v for k, v in BASE.items() if k != "position_limits"})
    with pytest.raises(ValueError, match="^Reach execution requires explicit approved_dynamics in the hardware limits$"):
        load(tmp_path, BASE, require_approved_dynamics=True)
    config = dict(BASE, approved_dynamics=dict(APPROVED, max_speed_m_s=2))
    with pytest.raises(ValueError, match="^preview tolerance must be positive$"):
        load(tmp_path, dict(config, position_tolerance_m=0))
    with pytest.raises(ValueError) as caught:
        load(tmp_path, config)
    assert str(caught.value) == "Cartesian dynamics are outside Franky 0.9.1's relative factor range (0, 1]"


def test_legacy_summary_distinguishes_planner_axes(tmp_path):
    limits = load(tmp_path, BASE)
    diag, logger = EpisodeDiagnostics(), Mock()
    diag.begin("unit", 1, "test", None, 1, None)
    diag.emit(logger, now=2, timestamp=3, sample=None, raw=None, commanded=None, gripper=None,
              limits=limits, submitted_target=None, stage="test", reason=None, status="stopped",
              stop_requested=False, stop_confirmed=False)
    row = json.loads(logger.log.call_args.args[-1])
    assert row["configured_max_speed_m_s"] == .005
    assert row["dynamics_configuration_source"] == "legacy"
    assert row["actual_ee_speed_m_s"] is None
    assert row["relative_dynamics_factor"] == list(LEGACY_FACTORS)
    assert row["theoretical_planner_axis_limits_si"] == [
        .0011547005383792516, .0017764623667373101, .009237604307034013]


@pytest.mark.parametrize("config,digest", [
    (BASE, "4243ec40b2cd5ef568b415110ff3f543a0a1b4760119732f7b6ca2c0a26f8346"),
    (dict(BASE, approved_dynamics=APPROVED), "4769fc365211bded04dd7190bdeee460554d7b626ca75ff6a4df796af62847f8"),
])
def test_validator_request_unchanged(tmp_path, monkeypatch, config, digest):
    limits = load(tmp_path, config)
    q = (0., 0., 0., 1.)
    state = er.ResetState((.251, .125, .5), (.25, .125, .5), q, q, (0,)*7, 30, 123)
    start = er.Bounds((.2, .1, .4), (.4, .3, .52))
    plane = er.Bounds((.19, .09, .54), (.41, .31, .56))
    dynamic = er.DynamicReset(start, plane, .55, Path("unused"))
    plan = er.ResetPlan("abc", None, None, ((.275, .125, .5),), q, (10, 20, 5), dynamic)
    capture = Mock(side_effect=RuntimeError("captured"))
    monkeypatch.setattr(er, "validate_route", capture)
    with pytest.raises(RuntimeError, match="captured"):
        plan.prepare_dynamic(state, limits, None)
    payload = json.dumps(capture.call_args.args[1], allow_nan=False, sort_keys=True).encode()
    assert hashlib.sha256(payload).hexdigest() == digest


@pytest.mark.parametrize("key,at_limit,above", [
    ("max_speed_m_s", 1.1777945491468367, 1.177794549146837),
    ("max_acceleration_m_s2", 2.7712812921102037, 2.771281292110204),
    ("max_jerk_m_s3", 720.5331359486529, 720.533135948653),
])
def test_factor_one_and_adjacent_float(tmp_path, key, at_limit, above):
    profile = dict(APPROVED, **{key: at_limit})
    limits = load(tmp_path, dict(BASE, approved_dynamics=profile))
    assert limits.dynamics.factors[list(APPROVED).index(key)] == 1.
    profile[key] = above
    with pytest.raises(ValueError, match="relative factor range"):
        load(tmp_path, dict(BASE, approved_dynamics=profile))


def test_measured_velocity_uses_full_configured_norm(tmp_path):
    limits = load(tmp_path, dict(BASE, approved_dynamics=APPROVED))
    raw = Mock(joint_contact=(0,)*7, joint_collision=(0,)*7, cartesian_contact=(0,)*6, cartesian_collision=(0,)*6)
    sample = Mock(robot_mode="Move", current_errors=(), ee_position_base_m=(.25, .125, .5))
    sample.estimated_cartesian_velocity_base.linear_m_s = (.010, 0, 0)
    fm.check_motion_safety(sample, raw, limits, active=True)
    sample.estimated_cartesian_velocity_base.linear_m_s = (.008, .008, 0)
    with pytest.raises(RuntimeError, match="estimated linear speed exceeded the approved limit"):
        fm.check_motion_safety(sample, raw, limits, active=True)

@pytest.mark.parametrize("first_move", [True, False])
def test_removed_key_never_silently_ignored(tmp_path, first_move):
    for config in (dict(BASE, max_step_m=.001), dict(BASE, safety=dict(BASE, max_step_m=.001))):
        with pytest.raises(ValueError, match="was removed"):
            load(tmp_path, config, first_move=first_move)


@pytest.mark.parametrize("field", fm.POSITION_FIELDS)
def test_incomplete_or_invalid_roles(tmp_path, field):
    roles = equal_positions(.02)
    del roles[field]
    with pytest.raises(ValueError, match="position_limits"):
        load(tmp_path, dict(BASE, position_limits=roles))
    for bad in (0, -1, True, None, float("nan"), float("inf")):
        roles[field] = bad
        with pytest.raises(ValueError, match=field):
            load(tmp_path, dict(BASE, position_limits=roles))


def test_simulation_defaults_and_connection_guard(monkeypatch):
    from panda_deployment.diagnostics import configuration_summary
    limits = fm.Limits.load_offline()
    row = configuration_summary(limits, "offline")
    assert row["configuration_source"] == "simulation_default"
    assert Path(row["configuration_path"]) == fm.SIMULATION_DEFAULT
    assert row["warning_ratio"] == .8
    for name in ("tracking", "target"):
        assert row[name + "_error_limit_m"] == .020
        assert row[name + "_error_limit_mm"] == 20
        assert row[name + "_warning_threshold_m"] == .016
        assert row[name + "_warning_threshold_mm"] == 16
    sdk = Mock()
    monkeypatch.setattr(fm, "check_sdk", sdk)
    with pytest.raises(ValueError, match="offline"):
        fm.open_robot(limits, "unreachable")
    sdk.assert_not_called()


@pytest.mark.parametrize("role", ["tracking_error_limit_m", "target_error_limit_m"])
def test_offline_position_overlay_is_independent(tmp_path, role):
    path = tmp_path / "override.json"
    path.write_text(json.dumps({"position_limits": {role: .013}}))
    limits = fm.Limits.load_offline(path)
    assert limits.configuration_source == "offline_explicit"
    assert limits.configuration_path == str(path.resolve())
    assert getattr(limits, role) == .013
    assert sorted([limits.tracking_error_limit_m, limits.target_error_limit_m]) == [.013, .020]
    assert getattr(fm.Limits.load_offline(), role) == .020
    with pytest.raises(ValueError):
        fm.Limits.load(path, reach_only=True, require_approved_dynamics=True)


@pytest.mark.parametrize("bad", [0, -1, None, False, "0.02", math.nan, math.inf])
@pytest.mark.parametrize("role", ["tracking_error_limit_m", "target_error_limit_m"])
def test_invalid_offline_override_cannot_fall_back(tmp_path, bad, role):
    path = tmp_path / "invalid.json"
    path.write_text(json.dumps({"position_limits": {role: bad}}))
    with pytest.raises(ValueError, match=role):
        fm.Limits.load_offline(path)


@pytest.mark.parametrize("nested", [False, True])
def test_hardware_never_reads_defaults(tmp_path, monkeypatch, nested):
    from panda_deployment.diagnostics import configuration_summary
    monkeypatch.setattr(fm, "SIMULATION_DEFAULT", tmp_path / "does-not-exist.json")
    roles = dict(BASE["position_limits"], tracking_error_limit_m=.009, target_error_limit_m=.034)
    del roles["translation_budget_m"]
    config = dict(BASE, position_limits=roles, approved_dynamics=APPROVED, secret="not-for-log")
    if nested:
        config = dict(BASE, safety=config)
    opts = dict(reach_only=True, require_approved_dynamics=True)
    limits = load(tmp_path, config, **opts)
    row = configuration_summary(limits, "action-task")
    assert row["configuration_source"] == "hardware_explicit"
    assert row["execution_mode"] == "action-task"
    assert row["tracking_warning_threshold_mm"] == pytest.approx(7.2)
    assert row["target_warning_threshold_mm"] == pytest.approx(27.2)
    assert row["dynamics_source"] == "approved_dynamics"
    assert row["configured_velocity_m_s"] == .01
    assert row["relative_dynamics_factor"] == APPROVED_FACTORS
    assert limits.translation_budget_m is None and "not-for-log" not in json.dumps(row)
    for role in ("tracking_error_limit_m", "target_error_limit_m"):
        saved = roles.pop(role)
        with pytest.raises(ValueError, match=role):
            load(tmp_path, config, **opts)
        roles[role] = saved


@pytest.mark.parametrize("options", [{}, {"first_move": True},
                                    {"reach_only": True, "require_approved_dynamics": True}])
def test_offline_and_template_rejected_as_hardware(tmp_path, options):
    example = fm.SIMULATION_DEFAULT.parents[2] / "maintenance/configs/panda_cartesian_move.example.json"
    copied = tmp_path / "site.json"
    copied.write_bytes(fm.SIMULATION_DEFAULT.read_bytes())
    for path in (fm.SIMULATION_DEFAULT, copied, example):
        with pytest.raises(ValueError):
            fm.Limits.load(path, **options)
    with pytest.raises(ValueError, match="hardware limits"):
        load(tmp_path, dict(BASE, execution_mode="offline", approved_dynamics=APPROVED), **options)


def test_private_configuration_git_boundary():
    import subprocess
    root = fm.SIMULATION_DEFAULT.parents[2]
    if not (root / ".git").exists():
        pytest.skip("not a Git working tree")
    def git(*args):
        return subprocess.run(["git", *args], cwd=root, capture_output=True, check=False)
    assert git("check-ignore", "-q", "configs/local/panda_cartesian_move.json").returncode == 0
    assert git("ls-files", "configs/local/").stdout == b""
    for path in ("experts/unregistered/best.pt", "experts/reach/final.pt", "configs/lab.env.bak", "configs/hammer.limits.json", "models/hammer_body_yoloseg_best.pt"):
        assert git("check-ignore", "--no-index", "-q", path).returncode == 0
    assert git("ls-files", "--error-unmatch", "maintenance/configs/panda_cartesian_move.example.json").returncode == 0
    assert git("ls-files", "-ci", "--exclude-standard").stdout == b""
    for name in ("defaults/simulation.json", "lab.env.example",
                 "lab_hammer_limits.example.json", "lab_cad/hammer_body.obj", "lab_yolo_registry.json"):
        assert git("check-ignore", "--no-index", "-q", "configs/" + name).returncode == 1


def test_direct_motion_factors_preserve_site_behavior(tmp_path):
    from panda_deployment.diagnostics import configuration_summary
    from panda_deployment.cartesian_home import factors

    cfg = dict(BASE, measured_ee_speed_limit_m_s=.010)
    old = load(tmp_path, dict(cfg, approved_dynamics=APPROVED), require_approved_dynamics=True)
    direct = load(tmp_path, dict(cfg, relative_dynamics_factor=APPROVED_FACTORS),
                  require_approved_dynamics=True)
    assert direct.validator_limits() == old.validator_limits()
    assert direct.dynamics.planner_axis_limits == old.dynamics.planner_axis_limits
    assert factors(direct) == factors(old)
    assert direct.task_target_speed_m_s == pytest.approx(old.task_target_speed_m_s)
    info = configuration_summary(direct, "action-task")
    assert info["dynamics_source"] == "relative_dynamics_factor"
    assert info["relative_dynamics_factor"] == APPROVED_FACTORS
    assert info["measured_ee_speed_limit_m_s"] == .01
    for hold in (False, True):
        sdk = Mock()
        fm.make_motion(sdk, (.25, .125, .5), (0.,0.,0.,1.), direct, hold=hold)
        sdk.RelativeDynamicsFactor.assert_called_once_with(*APPROVED_FACTORS)
        assert sdk.CartesianMotion.call_args.kwargs["return_when_finished"] is not hold


def test_scalar_and_independent_measured_speed(tmp_path):
    from panda_deployment.cartesian_home import factors

    def site(factor, speed):
        safety = dict(BASE, relative_dynamics_factor=factor, measured_ee_speed_limit_m_s=speed)
        return load(tmp_path, dict(BASE, safety=safety), require_approved_dynamics=True, reach_only=True)
    a, b, c = site(.01, .01), site(.01, .004), site([.1,.02,.003], .004)
    assert a.dynamics.factors == b.dynamics.factors == (.01,)*3
    assert c.dynamics.factors == (.1,.02,.003)
    assert factors(c) == (.05,.02,.003)
    assert b.max_speed == c.max_speed == .004
    sample = Mock(robot_mode="Move", current_errors=(), ee_position_base_m=(.5,)*3)
    sample.estimated_cartesian_velocity_base.linear_m_s = (.003, .003, 0)
    raw = Mock(joint_contact=(0,)*7, joint_collision=(0,)*7, cartesian_contact=(0,)*6, cartesian_collision=(0,)*6)
    fm.check_motion_safety(sample, raw, a, active=True)
    for limits in (b,c):
        with pytest.raises(RuntimeError, match="linear speed"):
            fm.check_motion_safety(sample, raw, limits, active=True)


@pytest.mark.parametrize("factor", [None, True, 0, -1, 1.001, "0.01", {}, [], [.1], [.1,.2],
                                    [.1,0,.2], [.1,False,.2], [.2,float("nan"),.3],
                                    [.1,.1,float("inf")], [.1,.2,.3,.4]])
def test_bad_relative_factors(tmp_path, factor):
    with pytest.raises(ValueError, match="relative_dynamics_factor"):
        load(tmp_path, dict(BASE, relative_dynamics_factor=factor, measured_ee_speed_limit_m_s=.01))


def test_direct_factors_require_one_planner_and_explicit_supervision(tmp_path):
    cfg = dict(BASE, relative_dynamics_factor=1)
    with pytest.raises(ValueError, match="measured_ee_speed_limit"):
        load(tmp_path, cfg)
    for bad in (None, False, 0, float('inf')):
        with pytest.raises(ValueError, match="measured_ee_speed_limit"):
            load(tmp_path, dict(cfg, measured_ee_speed_limit_m_s=bad))
    cfg["measured_ee_speed_limit_m_s"] = .01
    assert load(tmp_path, cfg).dynamics.factors == (1,1,1)
    for key in ("approved_dynamics", *APPROVED):
        with pytest.raises(ValueError, match="conflicts"):
            load(tmp_path, dict(cfg, **{key: None}))
    with pytest.raises(ValueError, match="inside safety"):
        load(tmp_path, dict(cfg, safety=BASE))
    with pytest.raises(ValueError, match="first_move"):
        load(tmp_path, cfg, first_move=True)
    with pytest.raises(ValueError, match="replace approved_dynamics"):
        load(tmp_path, dict(BASE, approved_dynamics=dict(APPROVED, relative_dynamics_factor=.02)))


def test_numeric_motion_and_speed_diagnostics(tmp_path):
    from panda_deployment.diagnostics import configuration_summary
    from maintenance.check_reach_motion import check

    cfg = dict(BASE, relative_dynamics_factor=.05)
    with pytest.raises(ValueError, match="measured_ee_speed_limit"):
        load(tmp_path, cfg)
    cfg.update(measured_ee_speed_limit_m_s=.010)
    limits = load(tmp_path, cfg, require_approved_dynamics=True, reach_only=True)
    assert limits.dynamics == fm.ResolvedDynamics.from_factors(.05)
    sdk = Mock()
    fm.make_motion(sdk, (.25, .125, .5), (0.,0.,0.,1.), limits, hold=True)
    sdk.RelativeDynamicsFactor.assert_called_once_with(.05, .05, .05)
    info = configuration_summary(limits, "action-task")
    assert info["planning_speed_warning"] == "single_axis_planning_speed_exceeds_measured_limit"
    assert info["measured_ee_speed_limit_m_s"] == .01
    assert any("34 mm/s" in w and "10 mm/s" in w for w in check(limits, 64)[3])
    sample = Mock(robot_mode="Move", current_errors=(), ee_position_base_m=(.5,)*3)
    sample.estimated_cartesian_velocity_base.linear_m_s = (.011, 0, 0)
    raw = Mock(joint_contact=(0,)*7, joint_collision=(0,)*7, cartesian_contact=(0,)*6, cartesian_collision=(0,)*6)
    with pytest.raises(RuntimeError, match="linear speed"):
        fm.check_motion_safety(sample, raw, limits, active=True)
    baseline = load(tmp_path, dict(cfg, relative_dynamics_factor=APPROVED_FACTORS))
    assert "planning_speed_warning" not in configuration_summary(baseline, "action-task")
    assert load(tmp_path, dict(cfg, relative_dynamics_factor=.01)).planning_speed_warning == (
        "planning_speed_norm_exceeds_measured_limit")
    with pytest.raises(ValueError, match="relative_dynamics_factor"):
        load(tmp_path, dict(cfg, relative_dynamics_factor="ma_normal"))


def test_lab_workspace_faces_and_tcp_rotation():
    limits = fm.Limits.lab_reach()
    low, high = limits.tcp_workspace
    assert low == pytest.approx((.235, -.238, .01486837))
    assert high == pytest.approx((.735, .162, .37486837))
    for bound, sign in ((limits.workspace_min, -1), (limits.workspace_max, 1)):
        assert limits.contains(bound)
        limits.check_tcp(bound, (0,0,0,1), "target")
        for axis in range(3):
            outside = list(bound)
            outside[axis] += sign * 1e-6
            assert not limits.contains(outside)
            with pytest.raises(RuntimeError, match="target TCP"):
                limits.check_tcp(outside, (0,0,0,1), "target")
    # EE is inside, but a small pitch moves the TCP past the rear face.
    inside = (.2351, -.038, .149)
    assert limits.contains(inside)
    with pytest.raises(RuntimeError, match="actual TCP"):
        limits.check_tcp(inside, (0, math.sin(.002), 0, math.cos(.002)), "actual")


def test_lab_rejects_rotated_tcp_at_submission_and_during_motion():
    from types import SimpleNamespace
    import numpy as np
    from panda_deployment.perception.transforms import rotation_matrix_xyzw

    limits = fm.Limits.lab_reach()
    q = (0, math.sin(.002), 0, math.cos(.002))
    pose = np.eye(4)
    pose[:3, :3] = rotation_matrix_xyzw(q)
    pose[:3, 3] = (.236, -.038, .149)
    raw = SimpleNamespace(O_T_EE_c=pose.flatten(order="F").tolist(), joint_contact=[0]*7,
                          joint_collision=[0]*7, cartesian_contact=[0]*6, cartesian_collision=[0]*6)
    sample = SimpleNamespace(current_errors=(), robot_mode="Move", ee_position_base_m=tuple(pose[:3, 3]),
                             ee_quaternion_base_xyzw=q)
    fm.check_robot_interlocks(sample, raw, limits, active=True)
    target = (.2351, -.038, .149)
    cmd = SimpleNamespace(target_ee_position_base_m=target, target_ee_quaternion_base_xyzw=q)
    with pytest.raises(RuntimeError, match="target TCP"):
        fm.validate_cartesian_target(raw, sample, cmd, limits, origin=fm.LAB_HOME_EE, updating=True,
                                     stream=True, reach_stream=True, requested_distance=.0009)
    raw.O_T_EE_c[12:15] = target
    with pytest.raises(RuntimeError, match="commanded TCP"):
        fm.check_robot_interlocks(sample, raw, limits, active=True)
    sample.ee_position_base_m = target
    with pytest.raises(RuntimeError, match="actual TCP"):
        fm.check_robot_interlocks(sample, raw, limits, active=True)
