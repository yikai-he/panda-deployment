"""Standalone Lab inference for diagnostics and the hardware policy session."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np

from .action_adapter import (
    LAB_GRIPPER_ACTION, TRAINING_TARGET_MIN_M, TRAINING_TARGET_MAX_M,
    checked_action, lab_action_preview, lab_masked_action, task_control,
)
from .control_protocol import LAB_REACH_TASK, PUSH_TASK, REACH_TASK, REACH_TASKS
from .lab_tasks import bundled_checkpoint, CONTROL, ROOT, check_training, resolve_task, validate_contract

TASK = PUSH_TASK
LAYERS = (39, 256, 256, 4)


def checked_observation(observation: np.ndarray) -> np.ndarray:
    if observation.shape != (39,) or observation.dtype != np.float32 or not np.isfinite(observation).all():
        raise ValueError("expected a finite float32 observation of shape (39,)")
    return observation


def evaluate_mean(torch, layers: list, observation: np.ndarray, task=None) -> np.ndarray:
    with torch.inference_mode():
        value = torch.from_numpy(checked_observation(observation))
        for weight, bias in layers[:-1]:
            value = torch.relu(torch.nn.functional.linear(value, weight, bias))
        value = torch.nn.functional.linear(value, *layers[-1])
        action = checked_action(torch.tanh(value).numpy())
        if task == LAB_REACH_TASK:
            action[3] = LAB_GRIPPER_ACTION  # Native Lab Actor.execute masks the fourth output.
        return action


BC_KIND = "general_policy_multi_head_mse_v1"


FORMAT = "panda-sac-npz-v1"
CONTROLLER = "cartesian-dls-pd-v1"
REACH_CONTROLLER = "maniskill-pad-delta"
PARITY_TOLERANCE = 1e-5
NATIVE_CONTRACT = {
    "format": "native-sac-v1", "robot": "panda", "hidden_sizes": [256, 256],
    "activation": "relu", "heads": ["mean", "log_std"],
    "distribution": "tanh-squashed-diagonal-gaussian", "log_std_bounds": [-20, 2],
    "environment_identity": "panda-playground-b-policy20-scale0.005-reach-v1",
    "control_clock": "policy20",
    "observation": {"size": 39, "layout": "panda-native-39-xyzw", "normalization": "none"},
    "action": {"size": 4, "layout": "xyz-0.005-gripper-driver", "bounds": [-1, 1], "xyz_scale_m": task_control(TASK).xyz_scale_m},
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


def reach_environment(contract: dict) -> dict:
    if isinstance(contract, dict) and contract.get("schema") == "lab-v3":
        control = task_control(LAB_REACH_TASK)
        native = validate_contract("reach", contract)
        return dict(task=LAB_REACH_TASK, backend="maniskill-physx", home=contract["home"],
                    reference=control.reference, action_scale=control.xyz_scale_m,
                    control_freq=control.policy_hz, sim_freq=native["sim_freq"], horizon=native["horizon"])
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


class CubePolicy:
    """Single-task SAC mean head. PyTorch is imported only for policy inference."""

    source = "native_sac"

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
        if self.task in REACH_TASKS and sha256_file(path / "parity.npz") != self.metadata["parity_sha256"]:
            raise ValueError("policy parity digest mismatch")

        import torch

        self.torch = torch
        self.layers = load_mean_layers(weights, torch)

    def act(self, observation: np.ndarray) -> np.ndarray:
        return evaluate_mean(self.torch, self.layers, observation, self.task)


def checked_tensor(state, name, shape):
    import torch

    value = state.get(name)
    if (not isinstance(value, torch.Tensor) or value.shape != shape
            or value.dtype != torch.float32 or not torch.isfinite(value).all()):
        raise ValueError(f"Invalid actor tensor {name}")
    return value


def _checked_layer(state, name, weight_shape):
    """Linear and LayerNorm biases both match the first weight dimension."""
    return (checked_tensor(state, name + ".weight", weight_shape),
            checked_tensor(state, name + ".bias", weight_shape[:1]))


def _normalized_backbone(state, prefix, width):
    """Sawyer SAC and BC use the same layer indices with different activations."""
    layers = [_checked_layer(state, f"{prefix}.{i}", (width, 39 if i == 0 else width))
              for i in (0, 3, 5, 7)]
    return layers, _checked_layer(state, f"{prefix}.1", (width,))


class MockPolicy:
    """Deterministic test signal, not a task solver."""
    source = "mock"

    def act(self, obs):
        action = np.empty(4, np.float32)
        action[:3] = np.clip((obs[36:39] - obs[:3]) / CONTROL["scale"], -1., 1.)
        action[3] = 2 * obs[3] - 1
        return action


class SACExpert:
    """CPU inference with the deterministic SAC mean."""
    source = "native_sac"

    def __init__(self, cfg, payload):
        import torch

        contract, config = payload["contract"], payload["config"]
        check_training(cfg, contract)
        if contract["task"] == "button":
            self.button_layout = contract["layout"]["layouts"]["button"]
        # Older two-layer checkpoints predate the network field.
        architecture = (config.get("network", "relu"), config["hidden_sizes"], config["activation"])
        self.sawyer = architecture == ("sawyer", [256] * 4, "LayerNorm+Tanh/LeakyReLU(0.01)")
        if config["contract"] != contract or not (
                self.sawyer or architecture == ("relu", list(LAYERS[1:-1]), "ReLU")):
            raise ValueError("Incompatible checkpoint configuration")
        state = payload["actor"]

        if not (torch.all(checked_tensor(state, "action_scale", (4,)) == 1)
                and torch.all(checked_tensor(state, "action_bias", (4,)) == 0)):
            raise ValueError("Unexpected action scaling")
        self.torch = torch
        if self.sawyer:
            self.layers, self.norm = _normalized_backbone(state, "backbone", 256)
        else:
            self.layers = [_checked_layer(state, f"backbone.{i}", (out, inp))
                           for i, inp, out in zip((0, 2), LAYERS, LAYERS[1:])]
        self.layers.append(_checked_layer(state, "fc_mean", (4, 256)))

    def act(self, obs):
        if not self.sawyer:
            return evaluate_mean(self.torch, self.layers, obs)
        # Match ManiSkill Actor.raw_eval_action. LabPolicy applies the task mask.
        F = self.torch.nn.functional
        with self.torch.inference_mode():
            x = F.linear(self.torch.from_numpy(checked_observation(obs)), *self.layers[0])
            x = F.layer_norm(x, (256,), *self.norm).tanh()
            for layer in self.layers[1:-1]:
                x = F.leaky_relu(F.linear(x, *layer), negative_slope=0.01)
            return checked_action(F.linear(x, *self.layers[-1]).tanh().numpy())


class BCPolicy:
    """Bind the selected Lab task head once, independent of curriculum order."""
    source = "bc"

    def __init__(self, cfg, payload):
        import torch

        order, width = payload["task_order"], payload["hidden_dim"]
        task = cfg["task"]
        if (not isinstance(order, (list, tuple)) or not all(isinstance(t, str) and t for t in order)
                or len(set(order)) != len(order) or task not in order):
            raise ValueError(f"BC checkpoint has no unambiguous head for {task}")
        if type(width) is not int or width not in (256, 512):
            raise ValueError("Expected BC width 256 or 512")
        self.head = order.index(task)
        metadata = payload["metadata"]
        data = metadata.get("data_contract")
        if not isinstance(data, dict) or data.get("schema") != "lab-v3":
            raise ValueError("BC requires a Lab data_contract")
        trained = metadata.get("training_datasets")
        if "training_datasets" in metadata and (not isinstance(trained, dict) or task not in trained):
            raise ValueError(f"No training data recorded for BC head {task}")
        if len(order) > 1 and "task_contracts" not in data:
            raise ValueError("Multi-head BC requires per-task Lab contracts")
        check_training(cfg, data["task_contracts"].get(task) if "task_contracts" in data else data)
        state = payload["state_dict"]
        for name, bound in (("action_low", -1), ("action_high", 1)):
            if not torch.all(checked_tensor(state, name, (4,)) == bound):
                raise ValueError("BC action bounds must be [-1, 1]")

        self.layers, self.norm = _normalized_backbone(state, "shared_network", width)
        self.output = _checked_layer(state, f"mean_heads.{self.head}", (4, width))
        if "parity" in metadata:
            parity = metadata["parity"]
            rows = checked_tensor(parity, "observations", (8, 39))
            expected = checked_tensor(parity["actions"], task, (8, 4))
            actual = np.stack([self.act(row.numpy()) for row in rows])
            if not np.allclose(actual, expected.numpy(), atol=PARITY_TOLERANCE, rtol=0):
                raise ValueError("BC inference differs from training reference")

    def act(self, obs):
        import torch
        from torch.nn import functional as F

        with torch.inference_mode():
            x = F.linear(torch.from_numpy(obs), *self.layers[0])
            x = F.relu(F.layer_norm(x, x.shape, *self.norm))
            for layer in self.layers[1:]:
                x = F.relu(F.linear(x, *layer))
            # Match GeneralPolicy's action_low + (tanh + 1) / 2 * range.
            return (-1 + (F.linear(x, *self.output).tanh() + 1)).numpy()


def load_actor(cfg, checkpoint):
    path = Path(checkpoint)
    if cfg["task"] == "reach" and path.is_dir():
        return CubePolicy(path, expected_task=LAB_REACH_TASK)

    import torch

    path = path.resolve()
    if path.parent.parent == (ROOT / "experts").resolve() and path.name == "best.pt":
        manifest = json.loads((ROOT / "experts/manifest.json").read_text())
        record = manifest.get(cfg["task"])
        if not record or path != bundled_checkpoint(cfg["task"], ROOT):
            raise ValueError(f"Bundled Expert task mismatch: {path}")
        if sha256_file(path) != record["checkpoint_sha256"]:
            raise ValueError(f"Bundled Expert checksum mismatch: {path}")
    payload = torch.load(checkpoint, map_location="cpu", weights_only=True)
    if not isinstance(payload, dict):
        raise ValueError("Expected a SAC Expert or BC checkpoint")
    try:
        if payload.get("kind") == BC_KIND:
            return BCPolicy(cfg, payload)
        if "kind" not in payload and "policy" in payload:
            raise ValueError("Training snapshot lacks a deployable task order and Lab contracts. "
                             "Use save_panda_policy after Panda BC training.")
        if "kind" not in payload and "actor" in payload:
            return SACExpert(cfg, payload)
    except (AttributeError, KeyError, TypeError) as exc:
        raise ValueError(f"Incomplete policy checkpoint: {exc}") from exc
    raise ValueError("Unsupported policy checkpoint format")


class LabPolicy:
    def __init__(self, task, *, mock=False, checkpoint=None, task_config=None):
        if mock == (checkpoint is not None):
            raise ValueError("Select exactly one of mock or checkpoint")
        cfg = resolve_task(task, task_config)
        self.task = task
        self.closed = cfg["gripper_mode"] == "fixed_closed"
        self.actor = MockPolicy() if mock else load_actor(cfg, checkpoint)
        self.source = self.actor.source
        self.task_id = getattr(self.actor, "head", None)
        self.metadata = dict(source=self.source, task=task, task_id=self.task_id)

    def act(self, observation):
        if self.source == "mock":
            raise ValueError("Mock policy is preview only")
        return lab_masked_action(self.task, self._raw(observation)).astype(np.float32)

    def _raw(self, observation):
        obs = checked_observation(observation)
        if not 0 <= obs[3] <= 1 or (self.closed and obs[3] != 0):
            raise ValueError("Opening incompatible with task gripper mode")
        return self.actor.act(obs)

    def predict(self, observation):
        result = lab_action_preview(self.task, self._raw(observation), observation[:3])
        if self.source == "bc":
            result["task_id"] = self.task_id
        return dict(task=self.task, source=self.source, execution_disabled=True, **result)


def check_checkpoint(task, path, *, task_config=None):
    if not path.is_file():
        raise ValueError(f"Missing policy for {task} at {path}")
    model = LabPolicy(task, checkpoint=path, task_config=task_config)
    model.act(np.zeros(39, dtype=np.float32))
    return model.metadata
