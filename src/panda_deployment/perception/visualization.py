"""CPU-only CAD pose projection and RGB overlay helpers."""

from __future__ import annotations

from collections.abc import Mapping
from typing import Any

import numpy as np
import numpy.typing as npt

from .interfaces import RGBDFrame
from .transforms import rotation_xyzw, validate_transform


BOX_EDGES: tuple[tuple[int, int], ...] = (
    (0, 1), (1, 2), (2, 3), (3, 0),
    (4, 5), (5, 6), (6, 7), (7, 4),
    (0, 4), (1, 5), (2, 6), (3, 7),
)


def box_corners(bounds: npt.ArrayLike) -> np.ndarray:
    """Return eight consistently ordered corners from 2x3 CAD-space bounds."""
    value = np.asarray(bounds, dtype=np.float64)
    if value.shape != (2, 3) or not np.all(np.isfinite(value)):
        raise ValueError("bounds must be a finite 2x3 array")
    if np.any(value[1] <= value[0]):
        raise ValueError("each upper mesh bound must exceed its lower bound")
    low, high = value
    return np.array(
        [
            [low[0], low[1], low[2]],
            [high[0], low[1], low[2]],
            [high[0], high[1], low[2]],
            [low[0], high[1], low[2]],
            [low[0], low[1], high[2]],
            [high[0], low[1], high[2]],
            [high[0], high[1], high[2]],
            [low[0], high[1], high[2]],
        ],
        dtype=np.float64,
    )


def transform_object_points(
    points_object: npt.ArrayLike, T_camera_object: npt.ArrayLike
) -> np.ndarray:
    """Transform Nx3 CAD/object points into the optical camera frame."""
    points = np.asarray(points_object, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] != 3 or not np.all(np.isfinite(points)):
        raise ValueError("object points must be a finite Nx3 array")
    pose = validate_transform(np.asarray(T_camera_object, dtype=np.float64))
    return (pose[:3, :3] @ points.T).T + pose[:3, 3]


def project_camera_points(
    points_camera: npt.ArrayLike,
    K: npt.ArrayLike,
    distortion: npt.ArrayLike | None = None,
) -> np.ndarray | None:
    """Project optical-camera points with optional five-term plumb-bob distortion.

    Returns ``None`` when any point is on or behind the camera plane. The distortion
    order is ``[k1, k2, p1, p2, k3]``, matching the working Colab overlay.
    """
    points = np.asarray(points_camera, dtype=np.float64)
    intrinsics = np.asarray(K, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] != 3 or not np.all(np.isfinite(points)):
        raise ValueError("camera points must be a finite Nx3 array")
    if intrinsics.shape != (3, 3) or not np.all(np.isfinite(intrinsics)):
        raise ValueError("K must be a finite 3x3 matrix")
    if intrinsics[0, 0] <= 0 or intrinsics[1, 1] <= 0:
        raise ValueError("camera focal lengths must be positive")
    if np.any(points[:, 2] <= 1e-9):
        return None

    x = points[:, 0] / points[:, 2]
    y = points[:, 1] / points[:, 2]
    if distortion is not None:
        coefficients = np.asarray(distortion, dtype=np.float64).reshape(-1)
        if coefficients.size < 5 or not np.all(np.isfinite(coefficients[:5])):
            raise ValueError("distortion must provide finite k1,k2,p1,p2,k3")
        k1, k2, p1, p2, k3 = coefficients[:5]
        radius2 = x * x + y * y
        radial = 1 + k1 * radius2 + k2 * radius2**2 + k3 * radius2**3
        distorted_x = x * radial + 2 * p1 * x * y + p2 * (radius2 + 2 * x * x)
        distorted_y = y * radial + p1 * (radius2 + 2 * y * y) + 2 * p2 * x * y
        x, y = distorted_x, distorted_y

    u = intrinsics[0, 0] * x + intrinsics[0, 1] * y + intrinsics[0, 2]
    v = intrinsics[1, 0] * x + intrinsics[1, 1] * y + intrinsics[1, 2]
    return np.column_stack((u, v))


def project_object_points(
    points_object: npt.ArrayLike,
    T_camera_object: npt.ArrayLike,
    K: npt.ArrayLike,
    distortion: npt.ArrayLike | None = None,
) -> np.ndarray | None:
    return project_camera_points(
        transform_object_points(points_object, T_camera_object), K, distortion
    )


def draw_cad_overlay(
    rgb: np.ndarray,
    T_camera_object: npt.ArrayLike,
    K: npt.ArrayLike,
    corners_object: npt.ArrayLike,
    *,
    distortion: npt.ArrayLike | None = None,
    axis_length_m: float = 0.03,
    line_width: int = 2,
) -> np.ndarray:
    """Draw a CAD bounding box and object-frame axes on an RGB uint8 image."""
    if rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3:
        raise ValueError("rgb must be uint8 with shape (H,W,3)")
    if axis_length_m <= 0 or line_width <= 0:
        raise ValueError("axis length and line width must be positive")
    corners = np.asarray(corners_object, dtype=np.float64)
    if corners.shape != (8, 3):
        raise ValueError("corners_object must have shape (8,3)")

    projected = project_object_points(corners, T_camera_object, K, distortion)
    if projected is None:
        return rgb.copy()
    axis_points = np.array(
        [
            [0, 0, 0],
            [axis_length_m, 0, 0],
            [0, axis_length_m, 0],
            [0, 0, axis_length_m],
        ],
        dtype=np.float64,
    )
    projected_axes = project_object_points(
        axis_points, T_camera_object, K, distortion
    )
    if projected_axes is None:
        return rgb.copy()

    # OpenCV clips off-image lines, but its line endpoints must fit signed int32.
    points = np.vstack((projected, projected_axes))
    if not np.all(np.isfinite(points) & (np.abs(points) <= np.iinfo(np.int32).max)):
        return rgb.copy()
    import cv2

    result = np.ascontiguousarray(rgb.copy())
    pixels = np.rint(projected).astype(np.int32)
    for start, end in BOX_EDGES:
        cv2.line(
            result,
            tuple(pixels[start]),
            tuple(pixels[end]),
            (0, 255, 0),
            line_width,
            cv2.LINE_AA,
        )
    axes = np.rint(projected_axes).astype(np.int32)
    origin = tuple(axes[0])
    for endpoint, color in zip(
        axes[1:], ((255, 0, 0), (0, 255, 0), (0, 0, 255)), strict=True
    ):
        cv2.line(result, origin, tuple(endpoint), color, line_width, cv2.LINE_AA)
    if 0 <= origin[0] < rgb.shape[1] and 0 <= origin[1] < rgb.shape[0]:
        cv2.circle(result, origin, max(2, line_width + 1), (255, 255, 255), -1)
    return result


def draw_live_pose_view(
    frame: RGBDFrame,
    record: Mapping[str, Any],
    corners_object: np.ndarray,
    *,
    fps: float | None,
    valid_count: int,
    processed: int,
    recovery_successes: int,
    recovery_attempts: int,
) -> np.ndarray:
    """Render the current rectified frame and telemetry in OpenCV BGR order."""
    import cv2

    status = str(record["status"]).upper()
    rgb = frame.rgb
    pose = record["T_camera_object"] if record["valid"] else None
    if pose is None:
        state = "LOST" if record["tracker_state"] == "lost" else "INVALID"
        pose_lines = ("Translation XYZ (m): --", "Quaternion XYZW: --")
        heading = f"{state} / {status}"
    else:
        matrix = np.asarray(pose, dtype=np.float64)
        rgb = draw_cad_overlay(frame.rgb, matrix, frame.K, corners_object)
        quaternion_xyzw = rotation_xyzw(matrix[:3, :3])
        translation = "  ".join(f"{coordinate:+.4f}" for coordinate in matrix[:3, 3])
        quaternion = "  ".join(f"{coordinate:+.4f}" for coordinate in quaternion_xyzw)
        pose_lines = (f"Translation XYZ (m): {translation}", f"Quaternion XYZW: {quaternion}")
        heading = status
    fps_text = "--" if fps is None else f"{fps:.1f}"
    latency = record["end_to_end_ms"]
    latency_text = "--" if latency is None else f"{latency:.1f} ms"
    lines = (
        f"{heading}    Frame: {frame.frame_number}",
        *pose_lines,
        f"FPS: {fps_text}    Inference: {record['inference_ms']:.1f} ms    End-to-end: {latency_text}",
        f"Recovery: {recovery_successes}/{recovery_attempts}    Valid pose: {valid_count / processed:.1%} ({valid_count}/{processed})",
    )
    policy = record.get("policy")
    if policy is not None:
        action = policy["action"] if policy["action_valid"] else None
        action_line = "Action unavailable"
        if action is not None:
            action_line = "Action  " + "   ".join(
                f"{label}: {value:+.3f}" for label, value in zip(("X", "Y", "Z", "Gripper"), action)
            )
        policy_ms = policy["policy_inference_ms"]
        policy_latency = "--" if policy_ms is None else f"{policy_ms:.1f} ms"
        lines += (
            f"INFERENCE ONLY    {policy['task']}    {'loaded' if policy['policy_loaded'] else 'unavailable'}",
            f"Calibration: {policy['calibration_status']}    Robot state: {policy['robot_state_source']}",
            f"Observation: {'valid' if policy['observation_valid'] else 'invalid'}    "
            f"Policy: {'OK' if action is not None else 'unavailable'}    {policy_latency}",
            action_line,
        )
        state = policy.get("robot_state")
        if state is not None:
            raw = state["raw_pose7"]
            age = state["robot_state_age_ms"]
            width_m, ratio = state["gripper_width_m"], state["gripper_opening_ratio"]
            ee = state.get("ee_position_base_m") if raw is None else raw[:3]
            tcp = state.get("tcp_position_base_m")
            ee_xyz = "--" if ee is None else " ".join(f"{value:+.3f}" for value in ee)
            tcp_xyz = "--" if tcp is None else " ".join(f"{value:+.3f}" for value in tcp)
            width_text = "--" if width_m is None else f"{width_m:.3f} m"
            ratio_text = "--" if ratio is None else f"{ratio:.3f}"
            age_text = "--" if age is None else f"{age:.1f} ms"
            connection = "OK" if state["connection"] == "receiving" else state["connection"].upper()
            reference = {
                "ee_offset": "HISTORICAL / UNVERIFIED",
                "ee_proxy": "UNVERIFIED PROXY",
            }.get(state["tcp_reference"], "UNAVAILABLE")
            lines += (
                f"ROS1 state: {state['status'].upper()}    ROS connection: {connection}    Age: {age_text}",
                f"EE Base XYZ (m): {ee_xyz}",
                f"TCP Base XYZ (m): {tcp_xyz}    {reference}",
                f"Reported gripper width: {width_text}    Ratio: {ratio_text}",
            )
    height, width = rgb.shape[:2]
    view_height, view_width = height + len(lines) * 22 + 10, max(width, 520)
    # MP4 video backends can truncate the last row/column of odd-sized frames.
    view = np.full((view_height + view_height % 2, view_width + view_width % 2, 3), 24, dtype=np.uint8)
    cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR, dst=view[:height, :width])
    panel = view[height:]
    for index, line in enumerate(lines):
        color = (90, 150, 255) if index == 0 and pose is None else (235, 235, 235)
        cv2.putText(panel, line, (12, 21 + 22 * index), cv2.FONT_HERSHEY_SIMPLEX,
                    0.53, color, 1, cv2.LINE_AA)
    return view
