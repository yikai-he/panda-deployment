from dataclasses import replace

import numpy as np
import pytest

from helpers.perception import CAL, GOAL, frame, poses
from panda_deployment.perception.cube_symmetry import CUBE_ROTATIONS, upright_reach_rotation
from panda_deployment.perception.task_observation import TaskObservationBuilder
from panda_deployment.perception.transforms import rotation_xyzw


def yaw(deg):
    a = np.deg2rad(deg)
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


@pytest.mark.parametrize("heading", [0, 23, 45, -45, 93, 179])
def test_all_cube_symmetries_choose_same_heading(heading):
    raw = yaw(heading)
    expected = upright_reach_rotation(raw, np.eye(3))
    assert len(CUBE_ROTATIONS) == 24
    assert expected[2, 2] == 1
    assert expected[0, 0] >= np.sqrt(.5) - 1e-12
    for sym in CUBE_ROTATIONS:
        np.testing.assert_allclose(upright_reach_rotation(raw @ sym, np.eye(3)), expected, atol=1e-12)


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
    for sym in CUBE_ROTATIONS:
        np.testing.assert_allclose(upright_reach_rotation(raw @ sym, np.eye(3)), corrected)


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
    from scripts.reach_live_review import Episode, LabPolicy, W, compare, root

    model = LabPolicy("reach", checkpoint=root / "experts/reach/best.pt")
    tcp = [.43434483, -.03787401, .07428958]
    row = dict(tcp_world_m=(W @ np.r_[tcp, 1])[:3], gripper_opening_ratio=0., tcp_position_base_m=tcp)
    for x, y in ((.55, -.038), (.50, -.075), (.50, 0), (.60, -.075), (.60, 0)):
        ep = Episode("reach", dict(goal_mode="auto", table_z_base_m=0., reach_height_m=.15), None)
        builder = TaskObservationBuilder("reach", CAL, GOAL)
        pose = np.eye(4)
        pose[:3, 3] = [x, y, .02]
        prev = None
        for n, symmetry in enumerate(CUBE_ROTATIONS):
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
    from panda_deployment.perception.cube_symmetry import BUTTON_ROTATIONS, upright_button_rotation
    raw = np.array([[.03172304,.99949663,.00036269],
                    [.99899722,-.03169579,-.03159135],
                    [-.03156390,.00136440,-.99950088]])
    expected = raw @ np.array([[0,1,0],[1,0,0],[0,0,-1]])
    assert len(BUTTON_ROTATIONS) == 8
    builder = TaskObservationBuilder("button", CAL, GOAL)
    for i, sym in enumerate(BUTTON_ROTATIONS):
        obj = poses("button", i)
        obj["button_cap"].T_frame_object[:3,:3] = raw @ sym
        obs = builder.observe(frame(i), obj, [.4,0,.1], .08)
        np.testing.assert_allclose(obs[7:11], rotation_xyzw(yaw(90) @ expected), atol=1e-6)
        np.testing.assert_allclose(obs[25:29], obs[7:11], atol=1e-6)
        assert builder.button_orientation["policy_z_dot_up"] == pytest.approx(.99950088)
    # A sideways thin axis must not be reclassified as a different face.
    side = np.array([[0,0,1],[0,1,0],[-1,0,0]])
    assert upright_button_rotation(side, np.eye(3))[2,2] == 0
    builder.reset_history()
    assert builder.button_orientation is None
