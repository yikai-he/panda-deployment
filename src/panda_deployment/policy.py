"""Independent, deterministic CPU inference for the verified Panda cube SAC actor."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np

TASK = "panda-push-cube-v3"
FORMAT = "panda-sac-npz-v1"
CONTROLLER = "cartesian-dls-pd-v1"
LAYERS = (39, 256, 256, 4)
PARITY_TOLERANCE = 1e-5
NATIVE_CONTRACT = {
    "format": "native-sac-v1", "robot": "panda", "hidden_sizes": [256, 256],
    "activation": "relu", "heads": ["mean", "log_std"],
    "distribution": "tanh-squashed-diagonal-gaussian", "log_std_bounds": [-20, 2],
    "environment_identity": "panda-playground-b-policy20-scale0.005-reach-v1",
    "control_clock": "policy20",
    "observation": {"size": 39, "layout": "panda-native-39-xyzw", "normalization": "none"},
    "action": {"size": 4, "layout": "xyz-0.005-gripper-driver", "bounds": [-1, 1], "xyz_scale_m": 0.005},
}


def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify_native_contract(contract: dict, environment: dict) -> None:
    if contract != NATIVE_CONTRACT or (
        environment.get("task") != TASK or environment.get("robot") != "panda"
        or environment.get("backend") != "mjx-jax" or environment.get("clock") != "policy20"
        or environment.get("action_scale") != 0.005
        or environment.get("controller", CONTROLLER) != CONTROLLER
        or environment.get("task_version", 1) != 1
    ):
        raise ValueError(f"unsupported checkpoint contract, expected {TASK} / {CONTROLLER} / policy20")


def checked_observation(observation: np.ndarray) -> np.ndarray:
    if observation.shape != (39,) or observation.dtype != np.float32 or not np.isfinite(observation).all():
        raise ValueError("expected a finite float32 observation of shape (39,)")
    return observation


def checked_action(action: np.ndarray) -> np.ndarray:
    if action.shape != (4,) or not np.isfinite(action).all() or np.any(np.abs(action) > 1):
        raise ValueError("expected a finite action of shape (4,) within [-1, 1]")
    return action


def load_mean_layers(weights: Path, torch) -> list:
    layers = []
    with np.load(weights, allow_pickle=False) as archive:
        required = {f"{name}{i}" for i in range(len(LAYERS) - 1) for name in ("weight", "bias")}
        if set(archive.files) != required:
            raise ValueError("unexpected policy weight keys")
        for i, (n_in, n_out) in enumerate(zip(LAYERS, LAYERS[1:])):
            weight, bias = archive[f"weight{i}"], archive[f"bias{i}"]
            for name, value, shape in (("weight", weight, (n_out, n_in)), ("bias", bias, (n_out,))):
                if value.shape != shape or value.dtype != np.float32 or not np.isfinite(value).all():
                    raise ValueError(f"invalid policy {name}{i}, expected finite float32 {shape}")
            layers.append((torch.from_numpy(weight), torch.from_numpy(bias)))
    return layers


def evaluate_mean(torch, layers: list, observation: np.ndarray) -> np.ndarray:
    with torch.inference_mode():
        value = torch.from_numpy(checked_observation(observation))
        for weight, bias in layers[:-1]:
            value = torch.relu(torch.nn.functional.linear(value, weight, bias))
        value = torch.nn.functional.linear(value, *layers[-1])
        return checked_action(torch.tanh(value).numpy())


class CubePolicy:
    """Fixed task SAC mean head. PyTorch is imported only for policy inference."""

    def __init__(self, path: Path) -> None:
        manifest_path = path / "manifest.json"
        self.metadata = json.loads(manifest_path.read_text(encoding="utf-8"))
        if (self.metadata["format"] != FORMAT or self.metadata["inference"] != "tanh_mean"
                or self.metadata["controller"] != CONTROLLER):
            raise ValueError("unsupported policy artifact or inference mode")
        verify_native_contract(self.metadata["source_contract"], self.metadata["environment"])
        parity = self.metadata["parity"]
        if not (parity["samples"] > 0 and parity["task_id"] is None
                and 0 <= parity["mean_abs_error"] <= parity["max_abs_error"] <= PARITY_TOLERANCE):
            raise ValueError("policy artifact has no passing native inference parity results")
        weights = path / "model.npz"
        if sha256_file(weights) != self.metadata["model_sha256"]:
            raise ValueError("policy model digest mismatch")

        import torch

        self.torch = torch
        self.layers = load_mean_layers(weights, torch)

    def act(self, observation: np.ndarray) -> np.ndarray:
        return evaluate_mean(self.torch, self.layers, observation)
