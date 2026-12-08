"""Robot-independent RGB-D perception contracts."""

from .interfaces import ObjectPoseEstimate, RGBDFrame, TrackingStatus
from .tracker import PerceptionPipeline, TrackerState

__all__ = [
    "ObjectPoseEstimate",
    "PerceptionPipeline",
    "RGBDFrame",
    "TrackerState",
    "TrackingStatus",
]
