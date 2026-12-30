from dataclasses import replace

import numpy as np
import pytest

from helpers.perception import CAL, GOAL, frame, poses
from panda_deployment.lab_tasks import ROOT
from panda_deployment.perception.symmetry import BOX_ROTATIONS, YAW_ORDER, box_rotations, upright_rotation
from panda_deployment.perception.task_observation import TaskObservationBuilder
from panda_deployment.perception.transforms import rotation_xyzw


def yaw(deg):
    a = np.deg2rad(deg)
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


@pytest.mark.parametrize("heading", [0, 23, 45, -45, 93, 179])
def test_all_cube_symmetries_choose_same_heading(heading):
    raw = yaw(heading)
    expected = upright_rotation(raw, np.eye(3), BOX_ROTATIONS["cube"])
    assert len(BOX_ROTATIONS["cube"]) == 24
    assert expected[2, 2] == 1
    assert expected[0, 0] >= np.sqrt(.5) - 1e-12
    for sym in BOX_ROTATIONS["cube"]:
        np.testing.assert_allclose(upright_rotation(raw @ sym, np.eye(3), BOX_ROTATIONS["cube"]), expected, atol=1e-12)


def observe(builder, n, rotation, epoch=0):
    f = replace(frame(n), stream_epoch=epoch)
    obj = poses(builder.task, n)
    obj["cube"].T_frame_object[:3, :3] = rotation
    obs = builder.observe(f, obj, [.4, 0, .1], 0)
    np.testing.assert_array_equal(obj["cube"].T_frame_object[:3, :3], rotation)
    return obs


def test_reach_tilted_inverted_face_and_nonreach():
    # L515 sample in Base. Do not remove the measured tilt or change position.
    raw = np.array([[.05636379, .9967855, .05693735],
                    [.99805016, -.05778037, .02354688],
                    [.02676105, .05549895, -.99810006]])
    corrected = raw @ np.array([[0,1,0], [1,0,0], [0,0,-1]])
    builder = TaskObservationBuilder("reach", CAL, GOAL)
    other = TaskObservationBuilder("push_cube", CAL, GOAL)
    obs = observe(builder, 0, raw)
    original = observe(other, 0, raw)
    np.testing.assert_allclose(original[7:11], rotation_xyzw(yaw(90) @ raw), atol=1e-6)
    np.testing.assert_allclose(obs[7:11], rotation_xyzw(yaw(90) @ corrected), atol=1e-6)
    np.testing.assert_array_equal(obs[:7], original[:7])
    np.testing.assert_allclose(builder.reach_orientation["raw_world_xyzw"], original[7:11])
    np.testing.assert_allclose(builder.reach_orientation["policy_world_xyzw"], obs[7:11])
    assert other.reach_orientation is None
    for sym in BOX_ROTATIONS["cube"]:
        np.testing.assert_allclose(upright_rotation(raw @ sym, np.eye(3), BOX_ROTATIONS["cube"]), corrected)


def test_reach_tracks_through_yaw_boundary_and_resets():
    b = TaskObservationBuilder("reach", CAL, GOAL)
    first = observe(b, 0, yaw(44))
    flipped = yaw(46) @ np.diag([1, -1, -1])
    second = observe(b, 1, flipped)
    np.testing.assert_allclose(second[7:11], rotation_xyzw(yaw(136)), atol=1e-6)
    np.testing.assert_array_equal(second[18:36], first[:18])
    again = observe(b, 2, flipped, epoch=1)
    np.testing.assert_allclose(again[7:11], rotation_xyzw(yaw(46)), atol=1e-6)
    np.testing.assert_array_equal(again[:18], again[18:36])
    b.reset_history()
    assert b.reach_orientation is None and not b.rotations


def test_reach_live_diagnostic_matches_builder_at_five_positions():
    pytest.importorskip("torch")
    from tools.reach_live_review import Episode, LabPolicy, W, compare, root

    model = LabPolicy("reach", checkpoint=root / "experts/reach/best.pt")
    tcp = [.43434483, -.03787401, .07428958]
    row = dict(tcp_world_m=(W @ np.r_[tcp, 1])[:3], gripper_opening_ratio=0., tcp_position_base_m=tcp)
    for x, y in ((.55, -.038), (.50, -.075), (.50, 0), (.60, -.075), (.60, 0)):
        ep = Episode("reach", dict(goal_mode="auto", table_z_base_m=0., reach_height_m=.15), None)
        builder = TaskObservationBuilder("reach", CAL, GOAL)
        pose = np.eye(4)
        pose[:3, 3] = [x, y, .02]
        prev = None
        for n, symmetry in enumerate(BOX_ROTATIONS["cube"]):
            pose[:3, :3] = yaw(-3) @ symmetry
            objects = poses("reach", n)
            objects["cube"].T_frame_object[:] = np.linalg.inv(CAL["T_base_camera"]) @ pose
            obs = builder.observe(frame(n), objects, tcp, 0.)
            ep.initialize(obs)
            prev, record = compare(model, ep, pose, row, prev)
            np.testing.assert_allclose(record["upright_world_xyzw"], obs[7:11], atol=1e-6)
            np.testing.assert_allclose(record["upright_action"], model.act(obs), atol=1e-5)
            if not n:
                first = record["upright_action"]
            np.testing.assert_allclose(record["upright_action"], first, atol=1e-5)


def test_button_c15ac05e_preserves_thin_axis_and_history():
    raw = np.array([[.03172304,.99949663,.00036269],
                    [.99899722,-.03169579,-.03159135],
                    [-.03156390,.00136440,-.99950088]])
    expected = raw @ np.array([[0,1,0],[1,0,0],[0,0,-1]])
    assert len(BOX_ROTATIONS["button_cap"]) == 8
    builder = TaskObservationBuilder("button", CAL, GOAL)
    for i, sym in enumerate(BOX_ROTATIONS["button_cap"]):
        obj = poses("button", i)
        obj["button_cap"].T_frame_object[:3,:3] = raw @ sym
        obs = builder.observe(frame(i), obj, [.4,0,.1], .08)
        np.testing.assert_allclose(obs[7:11], rotation_xyzw(yaw(90) @ expected), atol=1e-6)
        np.testing.assert_allclose(obs[25:29], obs[7:11], atol=1e-6)
        assert builder.button_orientation["policy_z_dot_up"] == pytest.approx(.99950088)
    # A sideways thin axis must not be reclassified as a different face.
    side = np.array([[0,0,1],[0,1,0],[-1,0,0]])
    assert upright_rotation(side, np.eye(3), BOX_ROTATIONS["button_cap"])[2,2] == 0
    builder.reset_history()
    assert builder.button_orientation is None


@pytest.mark.parametrize("key,count,order", [
    ("cube", 24, 4), ("cuboid", 8, 2), ("button_cap", 8, 4),
])
def test_box_symmetries_match_cad(key, count, order):
    mesh = ROOT / "configs/lab_cad" / (key + ".obj")
    vertices = np.array([line.split()[1:4] for line in mesh.read_text().splitlines()
                         if line.startswith("v ")], dtype=float)
    group = BOX_ROTATIONS[key]
    np.testing.assert_array_equal(group, box_rotations(np.ptp(vertices, axis=0)))
    assert len(np.unique(group, axis=0)) == count
    assert YAW_ORDER[key] == order
    np.testing.assert_array_equal(np.linalg.det(group), np.ones(count))
    for rotation in group:
        assert set(map(tuple, vertices @ rotation)) == set(map(tuple, vertices))


@pytest.mark.parametrize("size", [(1, 1, 2), (2, 1, 1), (1, 2, 1), (1, 2, 3), (1, 1.000001, 2)])
def test_only_equal_edges_can_swap(size):
    group = box_rotations(size)
    assert len(group) == (4 if len(set(size)) == 3 else 8)
    for rotation in group:
        np.testing.assert_array_equal(abs(rotation) @ size, size)


@pytest.mark.parametrize("size", [(), (1, 2), (0, 1, 1), (-1, 2, 3), (1, np.inf, 1), (1, 1, np.nan)])
def test_invalid_box_dimensions(size):
    with pytest.raises(ValueError):
        box_rotations(size)
