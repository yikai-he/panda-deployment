import numpy as np
import pytest

from helpers.perception import CAL, GOAL, frame, poses
from panda_deployment.controller import load_lab_controller
from panda_deployment.control_protocol import RobotMeasurement
from panda_deployment.tasks.push import push_placement
from panda_deployment.lab_tasks import DYNAMIC_TASKS
from panda_deployment.perception.symmetry import BOX_ROTATIONS
from panda_deployment.perception.task_observation import TaskObservationBuilder
from panda_deployment.perception.transforms import rotation_matrix_xyzw, transform_point


def test_push_observation_preserves_tilt_and_long_axis_across_relabels():
    builder = TaskObservationBuilder("push_cuboid", CAL, GOAL)
    tilt = rotation_matrix_xyzw([0, np.sin(.03), 0, np.cos(.03)])
    assert len(BOX_ROTATIONS["cuboid"]) == 8
    for i, sym in enumerate(BOX_ROTATIONS["cuboid"]):
        objects = poses("push_cuboid", i)
        raw = objects["cuboid"].T_frame_object
        raw[:3, :3] = tilt @ sym
        obs = builder.observe(frame(i), objects, [.4, 0, .1], .08)
        expected = builder.world_base[:3, :3] @ tilt
        np.testing.assert_allclose(rotation_matrix_xyzw(obs[7:11]), expected, atol=1e-6)
        np.testing.assert_array_equal(obs[7:11], obs[25:29])
        assert builder.cuboid_orientation["raw_z_dot_up"] == pytest.approx(raw[2, 2])
        assert builder.cuboid_orientation["policy_z_dot_up"] == pytest.approx(tilt[2, 2])
    builder.reset_history()
    assert builder.cuboid_orientation is None


def test_placement_is_only_advisory():
    primary = dict(position_base_m=[.590686, -.039409, .01584], rotation_base=np.diag([-1, 1, -1]))
    report = push_placement(primary)
    assert not report["in_training_range"]
    assert report["shift_to_center_mm"] == pytest.approx([-60.686, 1.409])
    assert primary["position_base_m"] == [.590686, -.039409, .01584]
    primary["position_base_m"] = [.53, -.038, .02]
    assert push_placement(primary)["in_training_range"]
    primary["rotation_base"] = [[0,-1,0],[1,0,0],[0,0,1]]
    assert not push_placement(primary)["in_training_range"]


@pytest.mark.parametrize("task", DYNAMIC_TASKS)
@pytest.mark.parametrize("width,ee,action,q", [
    (.029, (.64, -.18, .28), (1, 0, 0, 1), (-2.88e-10, 0, 0, 1)),
    (.08, (.53, -.038, .11), (0, 0, -1, 1), (0, 0, 0, 1)),
    (.01, (.53, -.038, .39), (0, 0, 1, -1), (0, 0, 0, 1)),
])
def test_dynamic_projection_covers_every_opening(task, width, ee, action, q):
    adapter, limits = load_lab_controller(task, None)
    state = RobotMeasurement(1, ee, (0, 0, 0, 1), (0,)*7, (0,)*7, (0,)*6, width)
    def preview(bounds):
        return adapter.preview(action, measurement=state, commanded_orientation=q,
                               dynamic_tcp_workspace=bounds)
    with pytest.raises(RuntimeError, match="TCP is outside"):
        limits.check_tcp(preview(None).candidate_ee_target_base_m, q, "target")
    candidate = preview(limits.dynamic_tcp_workspace)
    assert "dynamic_tcp_workspace" in candidate.target_limit_reasons
    target = candidate.candidate_ee_target_base_m
    limits.check_tcp(target, q, "target")
    tcp = adapter.tcp_position_base(target, q, width)
    np.testing.assert_allclose(candidate.candidate_target_base_m, tcp)
    np.testing.assert_allclose(candidate.accumulated_target_world_m, transform_point(adapter.world_from_base, tcp))
    with pytest.raises(ValueError, match="No feasible"):
        preview(((.4, 0, .1), (.5, .1, .101)))


def test_push_boundary_from_logged_receipt():
    # Reconstruct the tiny commanded tilt and opening from the logged EE/TCP pair.
    adapter, limits = load_lab_controller("push_cuboid", None)
    old_target = np.array([.6396547030239005, -.18499999995766545, .2806399741242036])
    tcp = np.array([.6396547030204112, -.185, .20721911569057527])
    dz = float(tcp[2] - old_target[2])
    q = (-(tcp[1]-old_target[1])/(2*dz), (tcp[0]-old_target[0])/(2*dz), 0, 1)
    q = tuple(map(float, q))
    table = adapter.pads.table
    width = float(np.interp(dz, table[2:, 3], table[2:, 0]))
    ee = (.6440397225611979, -.17066449844751283, .19101509113727633 - dz)
    state = RobotMeasurement(1, ee, (0, 0, 0, 1), (0,)*7, (0,)*7, (0,)*6, width)
    action = [.018092254400253298/.02, -.004385019540786743/.02, .01620402455329895/.02, 0]
    with pytest.raises(RuntimeError, match="TCP is outside"):
        limits.check_tcp(old_target, q, "target")
    candidate = adapter.preview(action, measurement=state, commanded_orientation=q,
                                dynamic_tcp_workspace=limits.dynamic_tcp_workspace)
    assert candidate.target_limit_reasons == ("training_target_bounds", "dynamic_tcp_workspace")
    limits.check_tcp(candidate.candidate_ee_target_base_m, q, "target")
    np.testing.assert_allclose(candidate.candidate_ee_target_base_m, old_target + [0, .004, 0], rtol=0, atol=2e-9)


@pytest.mark.parametrize("task", DYNAMIC_TASKS)
def test_dynamic_margin_replays_low_push_target_without_changing_guard(task):
    from panda_deployment.diagnostics import dynamic_tcp_snapshot
    from panda_deployment.lab_tasks import start_xyzw
    adapter, limits = load_lab_controller(task, None)
    q = start_xyzw(task)
    def state(z):
        return RobotMeasurement(1, (.524094, -.050078, z), q, (0,)*7, (0,)*7, (0,)*6, .08)

    # Recreate the downward request from the last submission near the old floor.
    target = adapter.preview([.999, -.998, -1, -.92], measurement=state(.108),
                             dynamic_tcp_workspace=limits.dynamic_tcp_workspace)
    assert target.candidate_ee_target_base_m[2] == pytest.approx(.101370419)
    assert limits.dynamic_tcp_workspace[0][2] == .023
    actual = state(.097351870848)
    with pytest.raises(RuntimeError, match="actual TCP"):
        limits.check_tcp(actual.ee_position_base_m, q, "actual")
    feedback = dict(host_observed_monotonic_ns=1, registers=dict(gPO=3))
    snapshot = dynamic_tcp_snapshot(limits, actual, feedback, 2)
    assert snapshot["feedback_width"]["violation_axis"] is None
    worst = snapshot["worst_opening"]
    assert worst["width_m"] == .01
    assert worst["violation_axis"] == "z" and worst["nearest_face"] == "min"
    assert worst["violation_mm"] == pytest.approx(.018548152)
    assert dynamic_tcp_snapshot(limits, actual, feedback, 400000000)["feedback_width"] is None
    # The target margin must not create an automatic recovery move.
    held = adapter.preview([0, 0, -1, 0], measurement=state(.099),
                           dynamic_tcp_workspace=limits.dynamic_tcp_workspace)
    assert held.candidate_ee_target_base_m == pytest.approx(state(.099).ee_position_base_m)
    with pytest.raises(ValueError, match="outside"):
        adapter.preview([0, 0, 1, 0], measurement=actual,
                        dynamic_tcp_workspace=limits.dynamic_tcp_workspace)


def test_dynamic_timing_and_stop_summary():
    import json
    from types import SimpleNamespace
    from unittest.mock import Mock
    from panda_deployment.diagnostics import EpisodeDiagnostics
    adapter, limits = load_lab_controller("push_cuboid", None)
    diag = EpisodeDiagnostics()
    diag.period_ns = 125000000
    diag.begin("test", 0, "action-task", adapter.policy_task, 200, None)
    for i, delay in enumerate((100, 125, 180)):
        sent = i * 300000000
        diag.event("INFO", "robotiq_sent", sent_ns=sent)
        diag.event("INFO", "robotiq_ack", ack_ms=delay, feedback_ns=sent + delay * 1000000)
    pose = dict(ee_position_base_m=(.5, 0, .2), ee_quaternion_base_xyzw=(0, 0, 0, 1))
    start = SimpleNamespace(robot_time_ms=1, host_observed_monotonic_ns=1000000, **pose)
    end = SimpleNamespace(robot_time_ms=10, host_observed_monotonic_ns=10000000, **pose)
    diag.stop_observation(start, end, 1000000)
    logger = Mock()
    diag.emit(logger, now=1000000, timestamp=1, sample=start, raw=None, commanded=None,
              gripper=None, limits=limits, submitted_target=None, stage="moving", reason="stop_requested",
              status="stopped", stop_requested=True, stop_confirmed=True)
    row = json.loads(logger.log.call_args.args[-1])
    timing = row["dynamic_timing"]
    assert timing["echo_count"] == 3 and timing["echo_over_period"] == 1
    assert timing["mean_ack_ms"] == 135 and timing["max_ack_ms"] == 180
    assert timing["mean_echo_to_next_send_ms"] == 187.5
    assert row["stop_feedback"]["net_m"] == 0
    assert row["stop_feedback"]["peak_excursion_m"] is None
    assert row["dynamic_tcp"]["worst_opening"]["violation_mm"] == 0
    diag.begin("test", 2, "action-task", adapter.policy_task, 200, None)
    assert diag.echo_count == 0 and diag.stop_feedback is None


def test_push_held_height_preserves_horizontal_motion():
    # Episode ab46bb7c, observed position and width. The rejected action was
    # not logged, so exercise a synthetic +X, +Y, downward request.
    adapter, limits = load_lab_controller("push_cuboid", None)
    position = (.5337057071510523, -.044150649484993476, .10126218363750279)
    width = .05522123893805309
    state = RobotMeasurement(1, position, (0, 0, 0, 1), (0,)*7, (0,)*7, (0,)*6, width)
    candidate = adapter.preview([-.25, .75, -1, .2], measurement=state,
                                dynamic_tcp_workspace=limits.dynamic_tcp_workspace)
    target = candidate.candidate_ee_target_base_m
    np.testing.assert_allclose(np.subtract(target, position), [.015, .005, 0], atol=1e-12)
    assert "dynamic_tcp_workspace" in candidate.target_limit_reasons
    limits.check_tcp(target, state.ee_quaternion_base_xyzw, "target")
    tcp = adapter.tcp_position_base(target, state.ee_quaternion_base_xyzw, width)
    np.testing.assert_allclose(candidate.candidate_target_base_m, tcp)
    np.testing.assert_allclose(candidate.accumulated_target_world_m, transform_point(adapter.world_from_base, tcp))


@pytest.mark.parametrize("task", DYNAMIC_TASKS)
@pytest.mark.parametrize("axis", range(3))
@pytest.mark.parametrize("side", [-1, 1])
def test_dynamic_margin_is_directional_on_each_face(task, axis, side):
    from panda_deployment.lab_tasks import start_xyzw
    adapter, limits = load_lab_controller(task, None)
    q = start_xyzw(task)
    lower, upper = limits.dynamic_tcp_workspace
    offsets = adapter.pads.table[:, 1:] @ rotation_matrix_xyzw(q).T
    face = (lower[axis] - min(offsets[:, axis]) if side < 0
            else upper[axis] - max(offsets[:, axis]))

    def preview(clearance, step):
        pos = [.52, -.04, .2]
        pos[axis] = float(face - side * clearance)
        state = RobotMeasurement(1, pos, q, (0,)*7, (0,)*7, (0,)*6, .04)
        delta = np.zeros(3)
        delta[axis] = side * step
        action = [*(adapter.world_from_base[:3, :3] @ delta / .02), 0.]
        c = adapter.preview(action, measurement=state, dynamic_tcp_workspace=limits.dynamic_tcp_workspace)
        target = c.candidate_ee_target_base_m
        limits.check_tcp(target, q, "target")
        return (target[axis] - pos[axis]) * side

    assert preview(.002, .010) == pytest.approx(0)
    assert preview(.002, -.001) == pytest.approx(-.001)
    assert preview(.002, -.010) == pytest.approx(-.010)
    assert preview(.008, .010) == pytest.approx(.004)
    with pytest.raises(ValueError, match="outside"):
        preview(-.00001, -.010)


def test_tilted_corner_holds_two_axes_and_checks_both_orientations():
    adapter, limits = load_lab_controller("push_cuboid", None)
    q = (0., .001, 0., float(np.sqrt(1 - .001**2)))
    vertical = (0, 0, 0, 1)
    def preview(x, measured, commanded):
        state = RobotMeasurement(1, (x, -.184, .2), measured, (0,)*7, (0,)*7, (0,)*6, .08)
        return adapter.preview([1, -1, .5, -1], measurement=state, commanded_orientation=commanded,
                               dynamic_tcp_workspace=limits.dynamic_tcp_workspace)
    result = preview(.301, q, vertical)
    assert result.candidate_ee_target_base_m == pytest.approx((.301, -.184, .21))
    for measured, commanded in ((vertical, q), (q, vertical)):
        with pytest.raises(ValueError, match="outside"):
            preview(.30005, measured, commanded)


def test_push_f3ef7e57_no_downward_ratchet():
    # 52 accepted execution.jsonl receipts joined to sent actions by request_id.
    # Approximate upright EE = target EE + Base(submission TCP - target TCP).
    # Width uses the closest calibrated Z offset at the 227 feedback positions.
    # Replay fixed measurements, not a simulation of the resulting robot path.
    from pathlib import Path
    trace = np.loadtxt(Path(__file__).with_name("fixtures") / "push_f3ef7e57.csv",
                       delimiter=",", skiprows=1)
    adapter, limits = load_lab_controller("push_cuboid", None)
    q = (0, 0, 0, 1)
    assert len(trace) == 52 and trace[-1, -1] == pytest.approx(97.4125)
    for seq, x, y, z, width, ax, ay, az, tx, ty, tz in trace.tolist():
        m = RobotMeasurement(1, (x/1000, y/1000, z/1000), q, (0,)*7, (0,)*7, (0,)*6, width/1000)
        c = adapter.preview([ax, ay, az, 0.], measurement=m, dynamic_tcp_workspace=limits.dynamic_tcp_workspace)
        target = c.candidate_ee_target_base_m
        limits.check_tcp(target, q, "target")
        np.testing.assert_allclose(np.array(target[:2])*1000, [tx, ty], atol=.001)
        assert target[2] >= .101370419 - 1e-12
        if seq >= 1273:
            assert target[2] == pytest.approx(.101370419)
        adapter.accept(c)


@pytest.mark.parametrize("task", DYNAMIC_TASKS)
@pytest.mark.parametrize("axis", range(3))
@pytest.mark.parametrize("side", [-1, 1])
def test_dynamic_margin_anchor_only_changes_on_accept(task, axis, side):
    from panda_deployment.lab_tasks import start_xyzw
    adapter, limits = load_lab_controller(task, None)
    q = start_xyzw(task)
    bounds = limits.dynamic_tcp_workspace
    offsets = adapter.pads.table[:, 1:] @ rotation_matrix_xyzw(q).T
    face = bounds[int(side > 0)][axis] - side * max(side * offsets[:, axis])

    def preview(gap, step):
        pos = [.52, -.04, .2]
        pos[axis] = float(face - side * gap)
        state = RobotMeasurement(1, pos, q, (0,)*7, (0,)*7, (0,)*6, .04)
        delta = np.zeros(3)
        delta[axis] = side * step
        action = [*(adapter.world_from_base[:3, :3] @ delta / .02), 0.]
        c = adapter.preview(action, measurement=state, dynamic_tcp_workspace=bounds)
        return c, side * (face - c.candidate_ee_target_base_m[axis])

    adapter.accept(preview(.003, .01)[0])
    preview(.008, -.01)  # discarded preview must not change the anchor
    assert preview(.002, .01)[1] == pytest.approx(.003)
    adapter.accept(preview(.008, .01)[0])
    for gap in (.003, .002, .0001):
        candidate, clearance = preview(gap, .01)
        assert clearance == pytest.approx(.004)
        adapter.accept(candidate)
    assert preview(.001, -.01)[1] == pytest.approx(.011)
    with pytest.raises(ValueError, match="outside"):
        preview(-.00001, -.01)
    adapter.reset()
    assert preview(.001, .01)[1] == pytest.approx(.001)


def test_late_send_cannot_modify_closed_episode_echo_timing():
    from panda_deployment.diagnostics import EpisodeDiagnostics
    from panda_deployment.lab_tasks import LAB_POLICY_IDS

    diag = EpisodeDiagnostics()
    diag.begin("a", 0, "action-task", LAB_POLICY_IDS["push_cuboid"], 1, None)
    diag.event("INFO", "robotiq_ack", ack_ms=100, feedback_ns=100_000_000)
    diag.open = False
    diag.event("INFO", "robotiq_sent", sent_ns=200_000_000)
    assert diag.after_echo_count == 0 and len(diag.gripper_events) == 1
    diag.begin("b", 300_000_000, "action-task", LAB_POLICY_IDS["push_cuboid"], 1, None)
    diag.event("INFO", "robotiq_sent", sent_ns=400_000_000)
    assert diag.after_echo_count == diag.echo_count == 0
