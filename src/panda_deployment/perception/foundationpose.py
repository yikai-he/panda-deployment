"""Lazy GPU adapter for the pinned NVLabs FoundationPose backend."""

from __future__ import annotations

import os
import sys
from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import Protocol

import numpy as np

from ..tasks import registration_resolver
from .interfaces import RGBDFrame
from .transforms import validate_transform


class PoseEstimator(Protocol):
    """A registration must initialize the backend before track() can run."""

    def register(self, frame: RGBDFrame, mask: np.ndarray) -> np.ndarray: ...
    def track(self, frame: RGBDFrame) -> np.ndarray: ...


@dataclass(frozen=True)
class FoundationPoseConfig:
    repository: Path
    mesh: Path
    weights: Path
    debug_dir: Path
    register_iterations: int = 5
    track_iterations: int = 2


def foundationpose_model_files(repository: Path, weights: Path) -> tuple[Path, ...]:
    """Verify that the pinned predictors see the exact configured model files."""
    files = []
    for run in ("2024-01-11-20-02-45", "2023-10-28-18-33-37"):
        for name in ("config.yml", "model_best.pth"):
            configured = weights / run / name
            upstream = repository / "weights" / run / name
            if not configured.is_file():
                raise FileNotFoundError(f"FoundationPose model file missing: {configured}")
            if not upstream.is_file() or not upstream.samefile(configured):
                raise ValueError(
                    f"FoundationPose reads {upstream}. Link or mount the configured "
                    f"weights at {repository / 'weights'} so it resolves to {configured}."
                )
            files.append(upstream.resolve())
    return tuple(files)


@contextmanager
def _working_directory(path: Path) -> Iterator[None]:
    previous = Path.cwd()
    os.chdir(path)
    try:
        yield
    finally:
        os.chdir(previous)


class FoundationPoseEstimator:
    """Construct expensive GPU models once, then expose register/track methods.

    FoundationPose returns ``T_camera_object``; this convention is preserved.
    Imports occur only when this class is instantiated, so CPU tests can collect.
    """

    def __init__(self, config: FoundationPoseConfig) -> None:
        self.config = config
        self._registered = False
        self.dtype_diagnostics: dict[str, object] = {
            "register_calls": 0,
            "track_calls": 0,
            "register_input_dtypes": [],
            "track_input_dtypes": [],
            "output_dtypes": [],
        }
        if config.register_iterations <= 0 or config.track_iterations <= 0:
            raise ValueError("FoundationPose iteration counts must be positive")
        try:
            import torch
        except ImportError as exc:
            raise RuntimeError(
                "FoundationPose requires CUDA-enabled PyTorch and an NVIDIA GPU. "
                "Use a mock PoseEstimator for CPU development."
            ) from exc
        if not torch.cuda.is_available():
            raise RuntimeError(
                "FoundationPose requires an available NVIDIA CUDA GPU. "
                "Use a mock PoseEstimator for CPU development."
            )
        self.synchronize = torch.cuda.synchronize

        repository = config.repository.expanduser().resolve()
        mesh_path = config.mesh.expanduser().resolve()
        debug_dir = config.debug_dir.expanduser().resolve()
        if not (repository / "estimater.py").is_file() or not mesh_path.is_file():
            raise FileNotFoundError(
                f"FoundationPose needs estimater.py in {repository} and a CAD mesh at {mesh_path}"
            )
        foundationpose_model_files(repository, config.weights.expanduser().resolve())
        try:
            import nvdiffrast.torch as dr
            import trimesh
        except ImportError as exc:  # pragma: no cover - GPU environment only
            raise RuntimeError(
                "FoundationPose GPU dependencies are unavailable"
            ) from exc

        if not sys.path or sys.path[0] != str(repository):
            sys.path.insert(0, str(repository))
        try:
            with _working_directory(repository):
                import estimater

                if Path(estimater.__file__).resolve() != repository / "estimater.py":
                    raise RuntimeError("another FoundationPose checkout is already imported")
                mesh = trimesh.load(str(mesh_path), force="mesh")
                # Trimesh deliberately stores geometry as float64, including values
                # assigned from float32 arrays.  Keep that native representation for
                # the mesh object while passing explicit float32 model arrays across
                # the FoundationPose boundary.
                model_pts = np.ascontiguousarray(mesh.vertices, dtype=np.float32)
                model_normals = np.ascontiguousarray(
                    mesh.vertex_normals, dtype=np.float32
                )
                scorer, refiner = estimater.ScorePredictor(), estimater.PoseRefinePredictor()
                glctx = dr.RasterizeCudaContext()
                self._estimator = estimater.FoundationPose(
                    model_pts=model_pts,
                    model_normals=model_normals,
                    mesh=mesh,
                    scorer=scorer,
                    refiner=refiner,
                    debug_dir=str(debug_dir),
                    debug=0,
                    glctx=glctx,
                )
                self._estimator.diameter = np.float32(self._estimator.diameter)
                self.dtype_diagnostics.update(
                    {
                        "mesh_vertices_dtype": str(mesh.vertices.dtype),
                        "mesh_vertex_normals_dtype": str(mesh.vertex_normals.dtype),
                        "model_pts_dtype": str(model_pts.dtype),
                        "model_normals_dtype": str(model_normals.dtype),
                        "diameter_dtype": str(
                            np.asarray(self._estimator.diameter).dtype
                        ),
                    }
                )
        except Exception as exc:
            raise RuntimeError(f"FoundationPose initialization failed: {exc}") from exc

    def register(self, frame: RGBDFrame, mask: np.ndarray) -> np.ndarray:
        self._registered = False
        # Upstream can return a translation guess before writing pose_last.
        self._estimator.pose_last = None
        try:
            self.dtype_diagnostics["register_calls"] = (
                int(self.dtype_diagnostics["register_calls"]) + 1
            )
            self._record_dtypes(
                "register_input_dtypes",
                {
                    "K": str(frame.K.dtype),
                    "rgb": str(frame.rgb.dtype),
                    "depth": str(frame.depth_m.dtype),
                    "mask": str(np.asarray(mask).dtype),
                }
            )
            pose = self._estimator.register(
                K=frame.K,
                rgb=frame.rgb,
                depth=frame.depth_m,
                ob_mask=mask,
                iteration=self.config.register_iterations,
            )
            state = self._estimator.pose_last
            if state is None or tuple(state.shape) != (4, 4):
                raise ValueError("registration did not initialize FoundationPose tracking state")
            result = self._pose_result(pose)
            resolve = registration_resolver(self.config.mesh.name)
            if resolve is not None:
                centered = state.detach().cpu().numpy() if hasattr(state, "detach") else state
                result, flipped = resolve(result, centered, frame.K, mask)
                if flipped:
                    # track_one consumes pose_last in centered mesh coordinates.
                    updated = state.clone() if hasattr(state, "clone") else state.copy()
                    updated[:3, :2] *= -1
                    self._estimator.pose_last = updated
            self._registered = True
            return result
        except Exception as exc:
            raise RuntimeError(f"FoundationPose registration failed: {exc}") from exc

    def track(self, frame: RGBDFrame) -> np.ndarray:
        if not self._registered:
            raise RuntimeError("FoundationPose tracking requires successful registration")
        try:
            self.dtype_diagnostics["track_calls"] = (
                int(self.dtype_diagnostics["track_calls"]) + 1
            )
            self._record_dtypes(
                "track_input_dtypes",
                {
                    "K": str(frame.K.dtype),
                    "rgb": str(frame.rgb.dtype),
                    "depth": str(frame.depth_m.dtype),
                }
            )
            pose = self._estimator.track_one(
                rgb=frame.rgb,
                depth=frame.depth_m,
                K=frame.K,
                iteration=self.config.track_iterations,
            )
            return self._pose_result(pose)
        except Exception as exc:
            self._registered = False
            raise RuntimeError(f"FoundationPose tracking failed: {exc}") from exc

    def _record_dtypes(self, key: str, value: str | dict[str, str]) -> None:
        values = self.dtype_diagnostics[key]
        if value not in values:
            values.append(value)

    def _pose_result(self, pose: np.ndarray) -> np.ndarray:
        result = validate_transform(np.asarray(pose, dtype=np.float32))
        self._record_dtypes("output_dtypes", str(result.dtype))
        return result
