"""One independent registration/tracking state machine per Lab target."""
from __future__ import annotations

import os
import sys
import time
from pathlib import Path

import numpy as np
import yaml

from ..lab_tasks import ROOT, resolve_task
from .assets import resources
from .foundationpose import FoundationPoseConfig, FoundationPoseEstimator, foundationpose_model_files
from ..tasks.hammer.nail import AutoNailAxis, NailAxis, NailTracker
from ..tasks.hammer.diagnostics import NailDiagnostics
from .segmenter import MaskValidationConfig, Segmentation, keep_largest_component, validate_mask
from .tracker import PerceptionPipeline, PipelineConfig, PoseValidationConfig, RecoveryConfig


LAB_MASK = MaskValidationConfig(min_pixels=30, max_pixels=1_000_000, max_aspect_ratio=12,
                                min_fill_ratio=0.08, min_valid_depth_fraction=0.35)


class InstanceMask:
    """Single-class weights, native RGB-D grid. Never apply the 40 mm cube filter."""

    def __init__(self, model, name, device, confidence, mask_config, *, nms_iou=0.70):
        if model.task != "segment" or model.names != {0: name}:
            raise ValueError(f"Expected single-class segmentation model {{0: {name!r}}}")
        if not 0 < confidence <= 1:
            raise ValueError("Invalid detection confidence")
        if not 0 < nms_iou <= 1:
            raise ValueError("Invalid NMS IoU threshold")
        self.whole_hammer = name == "hammer_body"
        self.sizes = (640, 1280) if name in ("hammer_body", "window_handle_marker") else (640,)
        self.nms_iou = nms_iou
        self.model, self.device = model, device
        self.confidence, self.mask_config = confidence, mask_config

    def predict_masks(self, source):
        """Retry the same image only when no candidate meets the score threshold."""
        for size in self.sizes:
            results = self.model.predict(source=source, conf=self.confidence, iou=self.nms_iou,
                                         device=self.device, imgsz=size, retina_masks=True, verbose=False)
            if not results or results[0].masks is None or results[0].boxes is None:
                continue
            result = results[0]
            scores = result.boxes.conf.detach().cpu().numpy()
            masks = result.masks.data.detach().cpu().numpy()
            if len(masks) != len(scores):
                raise ValueError("Unpaired masks and scores")
            candidates = []
            for pixels, score in zip(masks, scores):
                if score >= self.confidence:
                    mask = pixels > 0.5
                    if self.whole_hammer and mask.ndim == 2:
                        mask = keep_largest_component(mask)
                    candidates.append((mask, float(score)))
            if candidates:
                return candidates
        return []

    def detect(self, frame):
        source = np.ascontiguousarray(frame.rgb[:, :, ::-1])
        candidates = [Segmentation(mask, score) for mask, score in self.predict_masks(source)
                      if validate_mask(frame, mask, self.mask_config)[0]]
        # Every Lab scene has exactly one instance per target. Avoid identity swaps.
        if len(candidates) > 1:
            raise ValueError("Ambiguous target: multiple valid instances")
        return candidates[0] if candidates else None


def foundationpose_runtime(cfg):
    """Validate site assets before loading GPU models. Support legacy inline configs."""
    if "foundationpose_config" in cfg:
        cfg = yaml.safe_load((ROOT / cfg["foundationpose_config"]).read_text())
    repo = ROOT / cfg["repository"]
    weights = ROOT / cfg["weights"] if cfg.get("weights") else repo / "weights"
    build = ROOT / cfg["cpp_build"] if cfg.get("cpp_build") else None
    env = cfg.get("conda_env")
    errors = []
    if env and os.getenv("CONDA_DEFAULT_ENV") != env and Path(sys.prefix).name != env:
        errors.append(f"Activate Conda environment: conda activate {env}")
    if build and not build.is_dir():
        errors.append(f"Missing C++ build directory: {build}")
    if not (repo / "estimater.py").is_file():
        errors.append(f"Missing {repo / 'estimater.py'}")
    try:
        foundationpose_model_files(repo, weights)
    except (FileNotFoundError, ValueError) as exc:
        errors.append(str(exc))
    if errors:
        raise ValueError("\n".join(errors))
    return repo, weights, build


def nail_axis(cfg):
    return NailAxis.load(ROOT / cfg.get("nail_axis_config", "configs/local/nail_axis.yaml"))


def timed_stage(call, metrics, key):
    """Wall time until the CPU-visible mask or pose is available."""
    def measured(*args, **kwargs):
        start = time.monotonic_ns()
        try:
            return call(*args, **kwargs)
        finally:
            metrics[key] = (time.monotonic_ns() - start) / 1e6
    return measured


class LabPipeline:
    def __init__(self, task, pipelines, *, task_config=None):
        if set(pipelines) != set(resolve_task(task, task_config)["observation_targets"]):
            raise ValueError("Task target mismatch")
        self.pipelines = pipelines
        self.stage_ms = {}

    @classmethod
    def build(cls, task, config_path, output, *, axis=None, task_config=None):
        task_config = resolve_task(task, task_config)
        cfg, targets = resources(task, config_path, task_config=task_config)
        for mesh, checkpoint, name in targets.values():
            if not checkpoint.is_file():
                raise FileNotFoundError(checkpoint)
        if "nail_disk" in targets and axis is None:
            axis = nail_axis(cfg)
        repository, weights, build = foundationpose_runtime(cfg)
        if build and str(build) not in sys.path:
            sys.path.insert(0, str(build))
        from ultralytics import YOLO

        pipelines = {}
        for key, (mesh, checkpoint, name) in targets.items():
            detector = InstanceMask(YOLO(str(checkpoint)), name, cfg["device"], cfg["confidence"],
                                    LAB_MASK, nms_iou=cfg["objects"][key].get("nms_iou", 0.70))
            if key == "nail_disk":
                diagnostics = NailDiagnostics(output) if isinstance(axis, AutoNailAxis) else None
                pipelines[key] = NailTracker(detector, axis, diagnostics)
                continue
            estimator = FoundationPoseEstimator(FoundationPoseConfig(
                repository=repository, weights=weights,
                mesh=mesh, debug_dir=Path(output) / "debug" / key))
            pose = PoseValidationConfig(max_translation_step_m=0.10,
                                        max_rotation_step_deg=90. if key == "hammer_body" else None,
                                        register_mask_center_max_m=0.15 if key == "hammer_body" else 0.07)
            pipelines[key] = PerceptionPipeline(
                key, detector, estimator, PipelineConfig(mask=LAB_MASK, pose=pose,
                                                         recovery=RecoveryConfig(cooldown_frames=2)))
        pipeline = cls(task, pipelines, task_config=task_config)
        for key, tracker in pipelines.items():
            if isinstance(tracker, NailTracker):
                detector = tracker.detector
                tracker.axis.estimate = timed_stage(tracker.axis.estimate, pipeline.stage_ms, "nail_depth")
            else:
                detector = tracker.segmenter
                estimator = tracker.estimator
                estimator.register = timed_stage(estimator.register, pipeline.stage_ms, "fp_register")
                estimator.track = timed_stage(estimator.track, pipeline.stage_ms, "fp_track")
            detector.detect = timed_stage(detector.detect, pipeline.stage_ms, key + "_yolo")
        return pipeline

    def process_frame(self, frame):
        self.stage_ms.clear()
        return {key: tracker.process_frame(frame) for key, tracker in self.pipelines.items()}
