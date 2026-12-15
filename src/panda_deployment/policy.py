"""Deterministic CPU inference for single-task Panda SAC artifacts."""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .control_protocol import POLICY_HZ, PUSH_TASK, REACH_TASK

TASK = PUSH_TASK
FORMAT = "panda-sac-npz-v1"
CONTROLLER = "cartesian-dls-pd-v1"
REACH_CONTROLLER = "maniskill-pad-delta"
LAYERS = (39, 256, 256, 4)
PARITY_TOLERANCE = 1e-5
TRAINING_TARGET_MIN_M = (-0.5, 0.35, 0.019)
TRAINING_TARGET_MAX_M = (0.5, 1.0, 0.5)
NATIVE_CONTRACT = {
    "format": "native-sac-v1", "robot": "panda", "hidden_sizes": [256, 256],
    "activation": "relu", "heads": ["mean", "log_std"],
    "distribution": "tanh-squashed-diagonal-gaussian", "log_std_bounds": [-20, 2],
    "environment_identity": "panda-playground-b-policy20-scale0.005-reach-v1",
    "control_clock": "policy20",
    "observation": {"size": 39, "layout": "panda-native-39-xyzw", "normalization": "none"},
    "action": {"size": 4, "layout": "xyz-0.005-gripper-driver", "bounds": [-1, 1], "xyz_scale_m": 0.005},
}


@dataclass(frozen=True)
class TaskControl:
    policy_hz: int
    xyz_scale_m: float
    reference: str

    @property
    def period_ns(self) -> int:
        return 1_000_000_000 // self.policy_hz


_TASK_CONTROLS = {
    PUSH_TASK: TaskControl(POLICY_HZ, NATIVE_CONTRACT["action"]["xyz_scale_m"], "previous_target"),
    REACH_TASK: TaskControl(8, 0.1, "measured"),
}


def task_control(task: str) -> TaskControl:
    if not isinstance(task, str) or task not in _TASK_CONTROLS:
        raise ValueError(f"unsupported Panda policy task: {task!r}")
    return _TASK_CONTROLS[task]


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


def reach_environment(contract: dict) -> dict:
    control = task_control(REACH_TASK)
    expected = {
        "schema": 1, "robot": "Franka Panda", "gripper": "Robotiq 2F-85",
        "simulator": "ManiSkill-PhysX", "task": REACH_TASK, "object_variant": "red-cube",
        "object_model": "40mm-box-50g", "reward": "reach-v3-tanh-success",
        "observation": "world-pad-midpoint-m,width/0.085,obj1-xyz-xyzw,zero7,previous18,goal3",
        "action": "world-xyz-delta,absolute-gripper-minus-open-plus-close",
        "reference": control.reference, "action_scale": control.xyz_scale_m,
        "control_freq": control.policy_hz, "sim_freq": 96, "horizon": 200,
        "workspace": [list(TRAINING_TARGET_MIN_M), list(TRAINING_TARGET_MAX_M)],
        "fixed_palm_wxyz": [0, 1, 0, 0], "benchmark": "tcp-xyz<=50mm",
    }
    if not isinstance(contract, dict) or any(contract.get(key) != value for key, value in expected.items()):
        raise ValueError("unsupported ManiSkill Reach red-cube checkpoint contract")
    return {"task": REACH_TASK, "robot": "panda", "backend": "maniskill-physx",
            "object_variant": "red-cube", "reward": contract["reward"], "reference": control.reference,
            "action_scale": control.xyz_scale_m, "control_freq": control.policy_hz,
            "sim_freq": contract["sim_freq"], "horizon": contract["horizon"]}


def verify_artifact_contract(manifest: dict) -> str:
    environment = manifest["environment"]
    task = environment["task"]
    control = task_control(task)
    controller = CONTROLLER if task == PUSH_TASK else REACH_CONTROLLER
    if (manifest["format"] != FORMAT or manifest["inference"] != "tanh_mean"
            or manifest["controller"] != controller or manifest["policy_hz"] != control.policy_hz):
        raise ValueError("unsupported policy artifact or inference mode")
    if task == PUSH_TASK:
        verify_native_contract(manifest["source_contract"], environment)
    elif environment != reach_environment(manifest["source_contract"]):
        raise ValueError("Reach artifact environment disagrees with its source contract")
    return task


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
    """Single-task SAC mean head. PyTorch is imported only for policy inference."""

    def __init__(self, path: Path, *, expected_task: str | None = None) -> None:
        manifest_path = path / "manifest.json"
        self.metadata = json.loads(manifest_path.read_text(encoding="utf-8"))
        self.task = verify_artifact_contract(self.metadata)
        if expected_task is not None and expected_task != self.task:
            raise ValueError(f"policy config task {expected_task!r} does not match artifact task {self.task!r}")
        parity = self.metadata["parity"]
        if not (parity["samples"] > 0 and parity["task_id"] is None
                and 0 <= parity["mean_abs_error"] <= parity["max_abs_error"] <= PARITY_TOLERANCE):
            raise ValueError("policy artifact has no passing native inference parity results")
        weights = path / "model.npz"
        if sha256_file(weights) != self.metadata["model_sha256"]:
            raise ValueError("policy model digest mismatch")
        if self.task == REACH_TASK and sha256_file(path / "parity.npz") != self.metadata["parity_sha256"]:
            raise ValueError("policy parity digest mismatch")

        import torch

        self.torch = torch
        self.layers = load_mean_layers(weights, torch)

    def act(self, observation: np.ndarray) -> np.ndarray:
        return evaluate_mean(self.torch, self.layers, observation)
