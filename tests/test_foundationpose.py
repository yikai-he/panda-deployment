import sys
from types import ModuleType, SimpleNamespace

import numpy as np
import pytest

from panda_deployment.perception.foundationpose import (
    FoundationPoseConfig,
    FoundationPoseEstimator,
    foundationpose_model_files,
)
from panda_deployment.perception.interfaces import RGBDFrame


class Float64Mesh:
    """Mirror Trimesh's documented float64 geometry storage contract."""

    def __init__(self):
        self.vertices = np.arange(24, dtype=np.float64).reshape(8, 3)
        self.vertex_normals = np.ones((8, 3), dtype=np.float64)


class FakeFoundationPose:
    last_kwargs = None

    def __init__(self, **kwargs):
        type(self).last_kwargs = kwargs
        self.diameter = np.float64(0.069282)
        self.initialize_tracking = True

    def register(self, **_kwargs):
        if self.initialize_tracking:
            self.pose_last = np.eye(4)
        return np.eye(4, dtype=np.float64)

    def track_one(self, **_kwargs):
        return np.eye(4, dtype=np.float64)


def create_weight_files(weights):
    for run in ("2024-01-11-20-02-45", "2023-10-28-18-33-37"):
        directory = weights / run
        directory.mkdir(parents=True)
        for name in ("config.yml", "model_best.pth"):
            (directory / name).touch()


@pytest.fixture
def adapter(tmp_path, monkeypatch):
    repository = tmp_path / "FoundationPose"
    weights = repository / "weights"
    repository.mkdir()
    create_weight_files(weights)
    (repository / "estimater.py").touch()
    mesh_path = tmp_path / "cube.obj"
    mesh_path.touch()

    trimesh = ModuleType("trimesh")
    trimesh.load = lambda *_args, **_kwargs: Float64Mesh()
    nvdiffrast = ModuleType("nvdiffrast")
    nvdiffrast_torch = ModuleType("nvdiffrast.torch")
    nvdiffrast_torch.RasterizeCudaContext = lambda: object()
    nvdiffrast.torch = nvdiffrast_torch
    estimater = ModuleType("estimater")
    estimater.__file__ = str(repository / "estimater.py")
    estimater.FoundationPose = FakeFoundationPose
    estimater.PoseRefinePredictor = lambda: object()
    estimater.ScorePredictor = lambda: object()
    for name, module in (("trimesh", trimesh), ("nvdiffrast", nvdiffrast),
                         ("nvdiffrast.torch", nvdiffrast_torch), ("estimater", estimater)):
        monkeypatch.setitem(sys.modules, name, module)
    monkeypatch.setattr(sys, "path", sys.path.copy())
    monkeypatch.setitem(sys.modules, "torch", SimpleNamespace(
        cuda=SimpleNamespace(is_available=lambda: True, synchronize=lambda: None),
    ))
    return FoundationPoseEstimator(FoundationPoseConfig(
        repository=repository, mesh=mesh_path, weights=weights, debug_dir=tmp_path / "debug",
    ))


def frame():
    return RGBDFrame(
        np.zeros((2, 2, 3), np.uint8), np.ones((2, 2), np.float32),
        np.eye(3, dtype=np.float32), 0, None, "camera",
    )


def test_adapter_separates_trimesh_storage_from_foundationpose_model_dtype(adapter):
    supplied = FakeFoundationPose.last_kwargs
    assert supplied["mesh"].vertices.dtype == np.float64
    assert supplied["mesh"].vertex_normals.dtype == np.float64
    assert supplied["model_pts"].dtype == np.float32
    assert supplied["model_normals"].dtype == np.float32
    assert supplied["model_pts"].flags.c_contiguous
    assert supplied["model_normals"].flags.c_contiguous
    assert adapter.dtype_diagnostics == {
        "register_calls": 0, "track_calls": 0,
        "register_input_dtypes": [], "track_input_dtypes": [], "output_dtypes": [],
        "mesh_vertices_dtype": "float64", "mesh_vertex_normals_dtype": "float64",
        "model_pts_dtype": "float32", "model_normals_dtype": "float32",
        "diameter_dtype": "float32",
    }

    value = frame()
    assert adapter.register(value, np.ones((2, 2), bool)).dtype == np.float32
    for _ in range(3):
        assert adapter.track(value).dtype == np.float32
    assert adapter.dtype_diagnostics["track_calls"] == 3
    assert len(adapter.dtype_diagnostics["track_input_dtypes"]) == 1
    assert adapter.dtype_diagnostics["output_dtypes"] == ["float32"]


def test_registration_rejects_pose_guess_and_clears_previous_state(adapter):
    value, mask = frame(), np.ones((2, 2), bool)
    adapter.register(value, mask)
    adapter._estimator.initialize_tracking = False
    with pytest.raises(RuntimeError, match="did not initialize FoundationPose tracking state"):
        adapter.register(value, mask)
    with pytest.raises(RuntimeError, match="successful registration"):
        adapter.track(value)


def test_cpu_is_rejected_before_importing_gpu_extensions(tmp_path, monkeypatch):
    monkeypatch.setitem(sys.modules, "torch", SimpleNamespace(
        cuda=SimpleNamespace(is_available=lambda: False),
    ))
    monkeypatch.setitem(sys.modules, "nvdiffrast", None)
    with pytest.raises(RuntimeError, match="available NVIDIA CUDA GPU"):
        FoundationPoseEstimator(FoundationPoseConfig(tmp_path, tmp_path, tmp_path, tmp_path))


def test_configured_weights_must_match_files_seen_by_pinned_backend(tmp_path):
    repository, supplied = tmp_path / "repo", tmp_path / "external"
    repository.mkdir()
    create_weight_files(supplied)
    with pytest.raises(ValueError, match="Link or mount"):
        foundationpose_model_files(repository, supplied)
    (repository / "weights").symlink_to(supplied, target_is_directory=True)
    model_files = foundationpose_model_files(repository, supplied)
    assert len(model_files) == 4
    assert all(path.is_relative_to(supplied) for path in model_files)


def test_hammer_registration_persists_visual_direction_in_tracking(adapter):
    from dataclasses import replace
    from panda_deployment.perception import hammer_pose as hp

    adapter.config = replace(adapter.config, mesh=hp.ROOT / "configs/lab_cad/hammer_body.obj")
    camera = RGBDFrame(np.zeros((480, 640, 3), np.uint8), np.ones((480, 640), np.float32),
                       np.array([[800.,0.,320.],[0.,800.,240.],[0.,0.,1.]]), 0, None, "camera")
    offset = np.eye(4)
    offset[:3, 3] = [.00345951, .005, 0.]
    centered = np.array([[0.,1.,0.,0.], [1.,0.,0.,0.], [0.,0.,-1.,.7], [0.,0.,0.,1.]])
    original = centered @ np.linalg.inv(offset)
    opposite = centered @ np.diag([-1.,-1.,1.,1.]) @ np.linalg.inv(offset)
    backend = adapter._estimator

    def register(**kwargs):
        backend.pose_last = centered.copy()
        return original.copy()

    backend.register = register
    backend.track_one = lambda **kwargs: backend.pose_last @ np.linalg.inv(offset)
    for expected in (original, opposite):
        mask = hp.silhouette(expected, camera.K, camera.depth_m.shape).astype(bool)
        np.testing.assert_allclose(adapter.register(camera, mask), expected, atol=1e-6)
        np.testing.assert_allclose(adapter.track(camera), expected, atol=1e-6)
        image = camera.rgb.copy()
        hp.draw_hammer(image, expected, camera.K)
        assert image.any()
    ambiguous = mask | hp.silhouette(original, camera.K, mask.shape).astype(bool)
    with pytest.raises(RuntimeError, match="Uncertain hammer head"):
        adapter.register(camera, ambiguous)
    with pytest.raises(RuntimeError, match="Uncertain hammer head"):
        adapter.register(camera, np.roll(mask, 180, axis=0))
    with pytest.raises(RuntimeError, match="requires successful registration"):
        adapter.track(camera)
    with pytest.raises(ValueError, match="mesh center"):
        hp.resolve_registration(original, original, camera.K, mask)
