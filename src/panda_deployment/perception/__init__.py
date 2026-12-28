"""Public perception types, loaded only when requested by a vision client."""

__all__ = [
    "ObjectPoseEstimate",
    "PerceptionPipeline",
    "RGBDFrame",
    "TrackerState",
    "TrackingStatus",
]


def __getattr__(name):
    # Opti imports perception.transforms without a tracker or camera stack.
    if name in ("PerceptionPipeline", "TrackerState"):
        from . import tracker
        return getattr(tracker, name)
    if name in ("ObjectPoseEstimate", "RGBDFrame", "TrackingStatus"):
        from . import interfaces
        return getattr(interfaces, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
