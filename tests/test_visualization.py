import cv2
import numpy as np
import pytest

from panda_deployment.perception.interfaces import RGBDFrame
from panda_deployment.perception.visualization import (
    box_corners,
    draw_cad_overlay,
    draw_live_pose_view,
    project_camera_points,
    project_object_points,
    transform_object_points,
)


def test_box_corners_preserve_actual_cad_bounds():
    bounds = np.array([[-0.02, -0.01, -0.03], [0.02, 0.03, 0.01]])
    corners = box_corners(bounds)
    np.testing.assert_allclose(corners.min(axis=0), bounds[0])
    np.testing.assert_allclose(corners.max(axis=0), bounds[1])
    assert np.unique(corners, axis=0).shape == (8, 3)


def test_transform_and_pinhole_projection_follow_T_camera_object():
    pose = np.eye(4)
    pose[:3, 3] = [0.1, -0.2, 2.0]
    point = np.array([[0.1, 0.2, 0.0]])
    camera = transform_object_points(point, pose)
    np.testing.assert_allclose(camera, [[0.2, 0.0, 2.0]])
    K = np.array([[100.0, 0, 50], [0, 120.0, 40], [0, 0, 1]])
    projected = project_object_points(point, pose, K)
    np.testing.assert_allclose(projected, [[60.0, 40.0]])


def test_projection_supports_colab_plumb_bob_order():
    point = np.array([[1.0, 0.0, 2.0]])
    K = np.array([[100.0, 0, 0], [0, 100.0, 0], [0, 0, 1]])
    projected = project_camera_points(point, K, [1.0, 0, 0, 0, 0])
    # x=0.5, r^2=0.25, radial=1.25 -> u=62.5
    np.testing.assert_allclose(projected, [[62.5, 0.0]])


def test_projection_rejects_geometry_behind_camera():
    K = np.eye(3)
    assert project_camera_points([[0, 0, -1]], K) is None


def test_draw_overlay_is_cpu_only_and_does_not_mutate_rgb():
    rgb = np.zeros((120, 160, 3), dtype=np.uint8)
    original = rgb.copy()
    pose = np.eye(4)
    pose[2, 3] = 1.0
    K = np.array([[100.0, 0, 80], [0, 100.0, 60], [0, 0, 1]])
    corners = box_corners([[-0.1, -0.1, -0.1], [0.1, 0.1, 0.1]])
    overlay = draw_cad_overlay(rgb, pose, K, corners, axis_length_m=0.1)
    np.testing.assert_array_equal(rgb, original)
    assert overlay.shape == rgb.shape
    assert overlay.dtype == np.uint8
    assert np.count_nonzero(overlay) > 0


def test_live_pose_uses_current_pinhole_grid_and_displays_xyzw(monkeypatch):
    text = []
    monkeypatch.setattr(cv2, "putText", lambda _image, label, *_: text.append(label))
    pose = np.eye(4)
    pose[:3, :3] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
    pose[:3, 3] = [0.01, -0.02, 0.5]
    K = np.array([[460.0, 0, 310], [0, 430, 225], [0, 0, 1]])
    rgb = np.broadcast_to(np.array([5, 10, 25], dtype=np.uint8), (480, 640, 3)).copy()
    frame = RGBDFrame(rgb, np.zeros((480, 640), np.float32), K, 1, None, "camera")
    corners = box_corners([[-0.02, -0.015, -0.03], [0.02, 0.01, 0.03]])
    record = dict(valid=True, status="tracked", T_camera_object=pose.tolist(),
                  tracker_state="tracking", inference_ms=29.2, end_to_end_ms=34.0)
    view = draw_live_pose_view(frame, record, corners, fps=30.0, valid_count=119,
                              processed=120, recovery_successes=1, recovery_attempts=1)
    expected = draw_cad_overlay(rgb, pose, K, corners)
    assert np.any(expected != rgb)
    np.testing.assert_array_equal(view[:480], expected[..., ::-1])
    assert text == ["TRACKED    Frame: 1", "Translation XYZ (m): +0.0100  -0.0200  +0.5000",
                    "Quaternion XYZW: +0.0000  +0.0000  +0.7071  +0.7071",
                    "FPS: 30.0    Inference: 29.2 ms    End-to-end: 34.0 ms",
                    "Recovery: 1/1    Valid pose: 99.2% (119/120)"]


def test_live_pose_labels_ee_and_historical_tcp_separately(monkeypatch):
    text = []
    monkeypatch.setattr(cv2, "putText", lambda _image, line, *_: text.append(line))
    frame = RGBDFrame(np.zeros((12, 16, 3), np.uint8), np.zeros((12, 16), np.float32), np.eye(3), 1, None, "camera")
    robot = dict(raw_pose7=None, ee_position_base_m=[0.25, 0.125, 0.5], tcp_position_base_m=[0.25, 0.224, 0.5],
                 tcp_reference="ee_offset", status="ok", connection="receiving", robot_state_age_ms=10,
                 gripper_width_m=0.08, gripper_opening_ratio=0.08 / 0.085)
    policy = dict(action=None, action_valid=False, policy_inference_ms=None, task="panda-push-cube-v3",
                  policy_loaded=True, calibration_status="uncalibrated", robot_state_source="ros1",
                  observation_valid=False, robot_state=robot)
    record = dict(valid=False, status="tracking_failed", tracker_state="lost", inference_ms=12.0,
                  end_to_end_ms=None, policy=policy)
    draw_live_pose_view(frame, record, box_corners([[-0.01] * 3, [0.01] * 3]), fps=None, valid_count=0,
                        processed=1, recovery_successes=0, recovery_attempts=1)
    assert "EE Base XYZ (m): +0.250 +0.125 +0.500" in text
    assert "TCP Base XYZ (m): +0.250 +0.224 +0.500    HISTORICAL / UNVERIFIED" in text


@pytest.mark.parametrize("tracker_state, status, label", [
    ("lost", "tracking_failed", "LOST / TRACKING_FAILED"),
    ("uninitialized", "detection_failed", "INVALID / DETECTION_FAILED"),
])
def test_invalid_live_pose_shows_current_rgb_without_stale_geometry(monkeypatch, tracker_state, status, label):
    text = []
    monkeypatch.setattr(cv2, "putText", lambda _image, line, *_: text.append(line))
    rgb = np.broadcast_to(np.array([15, 25, 50], dtype=np.uint8), (480, 640, 3))
    frame = RGBDFrame(rgb, np.zeros((480, 640), np.float32), np.eye(3), 2, None, "camera")
    corners = box_corners([[-0.02] * 3, [0.02] * 3])
    stale = np.eye(4)
    stale[2, 3] = 1.0
    record = dict(valid=False, status=status, T_camera_object=stale.tolist(),
                  tracker_state=tracker_state, inference_ms=12.0, end_to_end_ms=None)
    view = draw_live_pose_view(frame, record, corners, fps=None, valid_count=1, processed=2,
                              recovery_successes=0, recovery_attempts=1)
    np.testing.assert_array_equal(view[:480], rgb[..., ::-1])
    assert text[:3] == [f"{label}    Frame: 2", "Translation XYZ (m): --", "Quaternion XYZW: --"]
    assert "FPS: --" in text[3] and "End-to-end: --" in text[3]


@pytest.mark.parametrize("translation, draws", [((0, 0, -1), False), ((1e12, 0, 1), False),
                                                ((-0.8, 0, 1), True)])
def test_overlay_handles_unprojectable_and_partial_out_of_frame_geometry(translation, draws):
    rgb = np.zeros((120, 160, 3), dtype=np.uint8)
    pose = np.eye(4)
    pose[:3, 3] = translation
    K = np.array([[100.0, 0, 80], [0, 100.0, 60], [0, 0, 1]])
    corners = box_corners([[-0.1] * 3, [0.1] * 3])
    overlay = draw_cad_overlay(rgb, pose, K, corners)
    assert bool(np.any(overlay)) == draws
