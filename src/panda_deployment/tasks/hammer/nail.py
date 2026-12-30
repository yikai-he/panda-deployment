"""Estimate the sliding nail disk from its green face in aligned metric RGB-D."""
import logging

import numpy as np
import yaml

from ...perception.interfaces import ObjectPoseEstimate, TrackingStatus
from ...perception.transforms import validate_transform


ANGLE_LIMIT_DEG = 5.0
MIN_SPREAD_MM = 9.0


class NailAxis:
    """Training disk frame: +X faces out, -X is the insertion direction."""

    def __init__(self, camera, zero):
        self.camera = camera
        self.zero = validate_transform(np.asarray(zero, float))
        normal = self.zero[:3, 0]
        center = self.zero[:3, 3]
        if not isinstance(camera, str) or not camera.strip() or center[2] <= 0 or normal @ center >= -0.005:
            raise ValueError("Expected visible nail front (+X toward camera) and camera frame")

    @classmethod
    def load(cls, path):
        data = yaml.safe_load(path.read_text())
        if not isinstance(data, dict) or data.get("status") != "calibrated":
            raise ValueError(f"Measure the unloaded nail disk frame in {path}")
        return cls(data.get("camera_frame"), data.get("T_camera_disk_zero"))

    def estimate(self, frame, mask):
        v, u = np.nonzero(mask & (frame.depth_m > 0))
        if len(u) < 30:
            raise ValueError("Insufficient nail depth")
        rays = np.column_stack((u, v, np.ones(len(u)))) @ np.linalg.inv(frame.K).T
        points = rays * frame.depth_m[v, u, None]
        local = (points - self.zero[:3, 3]) @ self.zero[:3, :3]
        # Ignore the outer 4 mm where foreground/background depth often mixes.
        core = local[np.hypot(local[:, 1], local[:, 2]) <= 0.036]
        if len(core) < max(30, 0.4 * len(u)):
            raise ValueError("Mask off calibrated nail axis")
        # Face at local x = half thickness - insertion.
        travel = 0.005 - core[:, 0]
        median = np.median(travel)
        inliers = travel[np.abs(travel - median) <= 0.004]
        if len(inliers) < max(30, 0.65 * len(core)):
            raise ValueError("Inconsistent nail face depth")
        distance = float(np.median(inliers))
        if not -0.003 <= distance <= 0.053:
            raise ValueError("Nail outside 50 mm stroke")
        pose = self.zero.copy()
        pose[:3, 3] -= np.clip(distance, 0, 0.050) * self.zero[:3, 0]
        return pose


class NailTracker:
    def __init__(self, detector, axis, diagnostics=None):
        self.diagnostics = diagnostics
        self.detector = detector
        self.axis = axis
        self.previous = None

    def process_frame(self, frame):
        fields = dict(object_id="nail_disk", timestamp_ns=frame.timestamp_ns,
                      frame_id=frame.frame_id, source_frame_number=frame.frame_number)
        detection = None
        auto = isinstance(self.axis, AutoNailAxis) and self.axis.zero is None
        if auto:
            self.axis.fit = {}
            self.axis.cloud = None
        try:
            if frame.frame_id != self.axis.camera:
                raise ValueError("Nail calibration camera mismatch")
            detection = self.detector.detect(frame)
            if detection is None:
                raise ValueError("Missing nail mask")
            fields["detector_confidence"] = detection.confidence
            pose = self.axis.estimate(frame, detection.mask)
        except (ValueError, np.linalg.LinAlgError) as exc:
            self.previous = None
            fields["failure_reason"] = str(exc)
            pose = None
        if auto and self.diagnostics is not None:
            try:
                self.diagnostics.record(frame, detection, self.axis.fit, self.axis.cloud, fields.get("failure_reason"))
            except OSError as exc:
                logging.getLogger(__name__).warning("Nail diagnostics unavailable: %s", exc)
                self.diagnostics = None
        if pose is None:
            return ObjectPoseEstimate(**fields, T_frame_object=None, valid=False,
                                      status=TrackingStatus.DETECTION_FAILED)
        continuous = (self.previous is not None and self.previous[0] == frame.stream_epoch
                      and self.previous[1] < frame.frame_number)
        self.previous = (frame.stream_epoch, frame.frame_number)
        return ObjectPoseEstimate(**fields, T_frame_object=pose, valid=True,
                                  status=TrackingStatus.TRACKED if continuous else TrackingStatus.REGISTERED)


class AutoNailAxis:
    """One unloaded disk per live setup. Installation fixes the outward normal to Base +X."""

    def __init__(self, builder):
        from ...perception.transforms import invert
        self.camera = builder.camera
        self.base_camera = invert(builder.world_base) @ builder.world_camera
        self.camera_base = invert(self.base_camera)
        self._fixed = None

    @property
    def zero(self):
        return None if self._fixed is None else self._fixed.zero

    def freeze(self, center_base):
        if self._fixed is not None:
            raise RuntimeError("Nail zero already frozen")
        pose = self.camera_base.copy()
        pose[:3, 3] = self.camera_base[:3, :3] @ center_base + self.camera_base[:3, 3]
        self._fixed = NailAxis(self.camera, pose)

    def estimate(self, frame, mask):
        fixed = self._fixed
        if fixed is not None:
            return fixed.estimate(frame, mask)
        self.fit = dict(mask_pixels=int(np.count_nonzero(mask)))
        self.cloud = None
        # Intersect silhouette rays with the depth-derived face plane. Using
        # only valid depth pixels for the centroid would bias it toward holes.
        v, u = np.nonzero(mask)
        height, width = frame.depth_m.shape
        if (len(u) < 30 or u.min() == 0 or v.min() == 0
                or u.max() == width-1 or v.max() == height-1):
            raise ValueError("Missing or truncated nail face")
        rays = np.column_stack((u, v, np.ones(len(u)))) @ np.linalg.inv(frame.K).T
        rays = rays @ self.base_camera[:3, :3].T
        origin = self.base_camera[:3, 3]
        if np.any(rays[:, 0] >= -1e-6):
            raise ValueError("Expected nail face visible from Base +X")
        depth = frame.depth_m[v, u]
        valid = np.isfinite(depth) & (depth > 0)
        self.fit["valid_depth_pixels"] = int(valid.sum())
        if valid.sum() < max(30, .35 * len(u)):
            raise ValueError("Insufficient nail depth")
        points = origin + rays[valid] * depth[valid, None]
        face_x = np.median(points[:, 0])
        plane = origin + rays * ((face_x-origin[0]) / rays[:, 0, None])
        yz = plane[:, 1:]
        lo, hi = np.percentile(yz, [1, 99], axis=0)
        center = (lo + hi) / 2
        radius = np.linalg.norm(yz-center, axis=1)
        if (np.any(np.abs(hi-lo-.075) > .010) or np.mean(radius <= .044) < .96
                or np.mean(radius < .02) < .16):
            raise ValueError("Expected unobstructed 80 mm nail face")
        core_mask = radius[valid] <= .036
        core = points[core_mask]
        keep = core_mask & (np.abs(points[:, 0]-face_x) <= .004)
        inside = points[keep]
        self.fit.update(core_points=len(core), inliers=len(inside), center_height_mm=float(center[1]*1000))
        if len(inside) < max(30, .65 * len(core), .4 * len(points)):
            raise ValueError("Inconsistent nail plane depth")
        # Reject tilted faces and narrow strips of depth with no usable normal.
        _, spread, axes = np.linalg.svd(inside-inside.mean(axis=0), full_matrices=False)
        # SVD sign is arbitrary. Orient toward +X for reproducible signed components.
        normal = axes[-1] if axes[-1, 0] >= 0 else -axes[-1]
        angle = float(np.degrees(np.arccos(np.clip(normal[0], 0, 1))))
        std = spread / np.sqrt(len(inside)) * 1000
        narrow = bool(spread[1] < (MIN_SPREAD_MM/1000)*np.sqrt(len(inside)))
        tilted = bool(normal[0] < np.cos(np.deg2rad(ANGLE_LIMIT_DEG)))
        self.fit.update(angle_deg=angle, normal_base=normal.tolist(),
                        major_mm=float(std[0]), minor_mm=float(std[1]), residual_rms_mm=float(std[2]),
                        angle_exceeded=tilted, insufficient_spread=narrow,
                        angle_limit_deg=ANGLE_LIMIT_DEG, min_spread_mm=MIN_SPREAD_MM)
        self.cloud = (v[valid][keep], u[valid][keep], inside, normal)
        issues = []
        if narrow:
            issues.append(f"Nail depth spread insufficient ({std[1]:.3f} mm < {MIN_SPREAD_MM:g} mm)")
        if tilted:
            issues.append(f"Nail normal angle exceeded ({angle:.3f} deg > {ANGLE_LIMIT_DEG:g} deg from Base +X)")
        if issues:
            raise ValueError("; ".join(issues))
        if abs(center[1]-.110) > .015:
            raise ValueError("Expected nail center height 110 +/- 15 mm")
        base = np.eye(4)
        base[:3, 3] = [np.median(inside[:, 0])-.005, *center]
        return self.camera_base @ base


def check_zero(builder, zero_camera, estimates):
    from ...perception.transforms import transform_point

    zero = (builder.world_camera @ zero_camera)[:3, 3]
    disk = transform_point(builder.world_base, estimates["nail_disk"]["position_base_m"])
    if np.linalg.norm(zero - disk) > .003:
        raise ValueError("Restore the nail disk to its calibrated zero")
