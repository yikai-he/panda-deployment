"""One independent registration/tracking state machine per Lab-v3 target."""
from __future__ import annotations

import hashlib
import json
import os
import sys
import time
from pathlib import Path

import numpy as np
import yaml

from ..lab_tasks import ROOT, load_task
from .foundationpose import FoundationPoseConfig, FoundationPoseEstimator, foundationpose_model_files
from .nail_axis import NailAxis, NailTracker
from .segmenter import MaskValidationConfig, Segmentation, keep_largest_component, validate_mask
from .tracker import PerceptionPipeline, PipelineConfig, PoseValidationConfig, RecoveryConfig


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
        self.nms_iou = nms_iou
        self.model, self.device = model, device
        self.confidence, self.mask_config = confidence, mask_config

    def predict_masks(self, source):
        """Retry the same RGB image at higher resolution only for a missed hammer."""
        for size in ((640, 1280) if self.whole_hammer else (640,)):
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


def resources(task, config_path):
    cfg = yaml.safe_load(Path(config_path).read_text())
    folder = ROOT / "configs/lab_cad"
    manifest = json.loads((folder / "manifest.json").read_text())
    registry = json.loads((ROOT / cfg["registry"]).read_text())["objects"] if "registry" in cfg else None
    targets = {}
    for key in load_task(task)["observation_targets"]:
        spec = cfg["objects"][key]
        mesh = folder / f"{key}.obj"
        if hashlib.sha256(mesh.read_bytes()).hexdigest() != manifest["objects"][key]["sha256"]:
            raise ValueError(f"Unexpected simulation geometry for {key}")
        if key == "hammer_body" and spec["class"] != "hammer_body":
            raise ValueError("Whole-hammer CAD requires a whole-hammer mask")
        checkpoint = ROOT / spec["checkpoint"]
        if registry is not None:
            record = registry[key]
            if (task not in record["tasks"] or record["class_id"] != 0
                    or record["class_name"] != spec["class"]
                    or record["cad_sha256"] != manifest["objects"][key]["sha256"]
                    or ROOT / record["cad"] != mesh):
                raise ValueError(f"Registry mismatch for {task}/{key}")
            # Keep offline geometry checks usable on hosts without private weights.
            if checkpoint.is_file() and hashlib.sha256(checkpoint.read_bytes()).hexdigest() != record["sha256"]:
                raise ValueError(f"YOLO checksum mismatch for {key}")
        targets[key] = (mesh, checkpoint, spec["class"])
    return cfg, targets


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
    def __init__(self, task, pipelines):
        if set(pipelines) != set(load_task(task)["observation_targets"]):
            raise ValueError("Task target mismatch")
        self.pipelines = pipelines
        self.stage_ms = {}

    @classmethod
    def build(cls, task, config_path, output, *, axis=None):
        cfg, targets = resources(task, config_path)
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
            mask = MaskValidationConfig(min_pixels=30, max_pixels=1_000_000,
                                        max_aspect_ratio=12, min_fill_ratio=0.08,
                                        min_valid_depth_fraction=0.35)
            detector = InstanceMask(YOLO(str(checkpoint)), name, cfg["device"], cfg["confidence"],
                                    mask, nms_iou=cfg["objects"][key].get("nms_iou", 0.70))
            if key == "nail_disk":
                pipelines[key] = NailTracker(detector, axis)
                continue
            estimator = FoundationPoseEstimator(FoundationPoseConfig(
                repository=repository, weights=weights,
                mesh=mesh, debug_dir=Path(output) / "debug" / key))
            pose = PoseValidationConfig(max_translation_step_m=0.10,
                                        max_rotation_step_deg=90. if key == "hammer_body" else None,
                                        register_mask_center_max_m=0.15 if key == "hammer_body" else 0.07)
            pipelines[key] = PerceptionPipeline(
                key, detector, estimator, PipelineConfig(mask=mask, pose=pose,
                                                         recovery=RecoveryConfig(cooldown_frames=2)))
        pipeline = cls(task, pipelines)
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
