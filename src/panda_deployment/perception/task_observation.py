"""Reproduce ManiSkill Lab-v3 frame() from synchronized diagnostic decisions."""
from __future__ import annotations

import numpy as np

from ..lab_tasks import resolve_task
from ..policy import LAB_WORLD_FROM_BASE
from .cube_symmetry import upright_button_rotation, upright_cuboid_rotation, upright_reach_rotation
from .interfaces import TrackingStatus
from .transforms import rotation_xyzw, transform_point, validate_transform


def vector3(value):
    v = np.asarray(value, dtype=float)
    if v.shape != (3,) or not np.isfinite(v).all():
        raise ValueError("Expected finite xyz in metres")
    return v


def nearest_yaw(rotation, previous, order):
    """Choose equivalent upright box yaw nearest to the last decision."""
    options = []
    for i in range(order):
        a = i * 2 * np.pi / order
        c, s = np.cos(a), np.sin(a)
        options.append(rotation @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]))
    return max(options, key=lambda r: np.trace(previous.T @ r))


class TaskObservationBuilder:
    """One instance per episode. Call only for decisions, never every camera tick."""

    def __init__(self, task, calibration, goal_world_m, *, cad_from_task=None, task_config=None,
                 stabilize_yaw=False, nail_rotation_base=None, window_handle_offset_z_m=0.):
        self.window_handle_offset_z_m = float(window_handle_offset_z_m)
        if not np.isfinite(self.window_handle_offset_z_m) or (
                self.window_handle_offset_z_m and (task not in ("window_close", "window_open") or cad_from_task)):
            raise ValueError("Invalid or duplicate window marker correction")
        cfg = resolve_task(task, task_config)
        self.task = task
        self.targets = cfg["observation_targets"]
        if calibration["status"] != "calibrated" or not str(calibration.get("reference") or "").strip():
            raise ValueError("Verified camera calibration reference required")
        self.camera = calibration["camera_frame"]
        base_camera = validate_transform(np.asarray(calibration["T_base_camera"], float))
        if not self.camera or np.allclose(base_camera, np.eye(4)):
            raise ValueError("Expected calibrated camera frame and non-identity extrinsic")
        self.world_base = np.array(LAB_WORLD_FROM_BASE, float)
        self.world_camera = self.world_base @ base_camera
        self.goal = vector3(goal_world_m).copy()
        offsets = dict(cad_from_task or {})
        if not offsets.keys() <= set(self.targets):
            raise ValueError("Unknown CAD offset target")
        self.offsets = {k: validate_transform(np.array(offsets.get(k, np.eye(4)), float))
                        for k in self.targets}
        self.stabilize_yaw = stabilize_yaw
        self.nail_rotation = None
        if nail_rotation_base is not None:
            T = np.eye(4)
            R = np.asarray(nail_rotation_base, float)
            if task != "hammer" or R.shape != (3, 3):
                raise ValueError("Expected calibrated 3x3 nail rotation for Hammer")
            T[:3, :3] = R
            self.nail_rotation = (self.world_base @ validate_transform(T))[:3, :3]
        self.last_frame = None
        self.reset_history()

    def reset_history(self):
        self.previous = None
        self.rotations = {}
        self.reach_orientation = None
        self.cuboid_orientation = None
        self.button_orientation = None

    def observe(self, frame, poses, tcp_base_m, width_m):
        try:
            return self._observe(frame, poses, tcp_base_m, width_m)
        except Exception:
            self.reset_history()
            raise

    def object_world(self, frame, poses, key):
        p = poses[key]
        if (frame.frame_id != self.camera or not p.valid or p.object_id != key or p.frame_id != frame.frame_id
                or p.timestamp_ns != frame.timestamp_ns or p.source_frame_number != frame.frame_number):
            raise ValueError(f"{key}: missing or unsynchronized pose")
        world = self.world_camera @ validate_transform(p.T_frame_object) @ self.offsets[key]
        # Base and Policy World share +Z. A symmetric CAD can flip its local Z.
        world[2, 3] += self.window_handle_offset_z_m
        return world

    def _observe(self, frame, poses, tcp_base_m, width_m):
        if frame.frame_id != self.camera or set(poses) != set(self.targets):
            raise ValueError("Camera or task target mismatch")
        if self.last_frame is not None:
            epoch, number = self.last_frame
            if epoch != frame.stream_epoch:
                self.reset_history()
            elif frame.frame_number <= number:
                raise ValueError("Duplicate or reordered decision frame")
        self.last_frame = (frame.stream_epoch, frame.frame_number)
        if not np.isfinite(width_m) or not 0 <= width_m <= 0.085:
            raise ValueError("Expected pad separation in metres, 0 to 0.085")
        current = np.zeros(18, np.float32)
        current[:3] = transform_point(self.world_base, vector3(tcp_base_m))
        current[3] = width_m / 0.085
        if any(p.status != TrackingStatus.TRACKED for p in poses.values()):
            self.reset_history()
        for i, key in enumerate(self.targets):
            world = self.object_world(frame, poses, key)
            j = 4 + 7 * i
            current[j:j+3] = world[:3, 3]
            if self.task.startswith("window_"):
                continue  # ManiSkill uses four literal zeros, not identity xyzw.
            R = world[:3, :3]
            if key == "nail_disk" and self.nail_rotation is not None:
                R = self.nail_rotation
            order = {"cube": 4, "cuboid": 2, "button_cap": 4}.get(key)
            cuboid = self.task == "push_cuboid" and key == "cuboid"
            button = self.task == "button" and key == "button_cap"
            if button or cuboid or (self.task == "reach" and key == "cube"):
                # First reference is Base axes expressed in Policy World.
                reference = self.rotations.get(key, self.world_base[:3, :3])
                resolve = {"button": upright_button_rotation, "push_cuboid": upright_cuboid_rotation,
                           "reach": upright_reach_rotation}[self.task]
                corrected = resolve(R, reference)
                orientation = dict(
                    raw_world_xyzw=rotation_xyzw(R).tolist(),
                    policy_world_xyzw=rotation_xyzw(corrected).tolist(),
                    raw_z_dot_up=float(R[2, 2]), policy_z_dot_up=float(corrected[2, 2]))
                if button:
                    self.button_orientation = orientation
                elif cuboid:
                    self.cuboid_orientation = orientation
                else:
                    self.reach_orientation = orientation
                R = corrected
            elif self.stabilize_yaw and order and key in self.rotations:
                R = nearest_yaw(R, self.rotations[key], order)
            self.rotations[key] = R.copy()
            current[j+3:j+7] = rotation_xyzw(R)
        prev = current if self.previous is None else self.previous
        observation = np.concatenate((current, prev, self.goal)).astype(np.float32)
        if not np.isfinite(observation).all():
            raise ValueError("Non-finite observation")
        self.previous = current
        return observation
