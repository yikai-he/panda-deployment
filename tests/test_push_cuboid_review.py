import numpy as np
import pytest

from helpers.perception import CAL, GOAL, frame, poses
from panda_deployment.controller import load_lab_controller
from panda_deployment.control_protocol import RobotMeasurement
from panda_deployment.lab_initialization import push_placement
from panda_deployment.lab_tasks import DYNAMIC_TASKS
from panda_deployment.perception.cube_symmetry import CUBOID_ROTATIONS
from panda_deployment.perception.task_observation import TaskObservationBuilder
from panda_deployment.perception.transforms import rotation_matrix_xyzw, transform_point


def test_push_observation_preserves_tilt_and_long_axis_across_relabels():
    builder = TaskObservationBuilder("push_cuboid", CAL, GOAL)
    tilt = rotation_matrix_xyzw([0, np.sin(.03), 0, np.cos(.03)])
    assert len(CUBOID_ROTATIONS) == 8
    for i, sym in enumerate(CUBOID_ROTATIONS):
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
    np.testing.assert_allclose(candidate.candidate_ee_target_base_m, old_target, rtol=0, atol=2e-9)
