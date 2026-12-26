"""Estimate the sliding nail disk from its green face in aligned metric RGB-D."""
import numpy as np
import yaml

from .interfaces import ObjectPoseEstimate, TrackingStatus
from .transforms import validate_transform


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
    def __init__(self, detector, axis):
        self.detector = detector
        self.axis = axis
        self.previous = None

    def process_frame(self, frame):
        fields = dict(object_id="nail_disk", timestamp_ns=frame.timestamp_ns,
                      frame_id=frame.frame_id, source_frame_number=frame.frame_number)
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
            return ObjectPoseEstimate(**fields, T_frame_object=None, valid=False,
                                      status=TrackingStatus.DETECTION_FAILED, failure_reason=str(exc))
        continuous = (self.previous is not None and self.previous[0] == frame.stream_epoch
                      and self.previous[1] < frame.frame_number)
        self.previous = (frame.stream_epoch, frame.frame_number)
        return ObjectPoseEstimate(**fields, T_frame_object=pose, valid=True,
                                  status=TrackingStatus.TRACKED if continuous else TrackingStatus.REGISTERED)
