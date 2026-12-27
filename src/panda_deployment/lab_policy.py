"""Standalone Lab-v3 inference for diagnostics and the hardware policy session."""
import hashlib
import json
from pathlib import Path

import numpy as np

from .action_adapter import lab_action_preview, lab_masked_action
from .lab_tasks import CONTROL, ROOT, check_training, load_task
from .policy import LAYERS, checked_action, checked_observation, evaluate_mean

BC_KIND = "general_policy_multi_head_mse_v1"


def checked_tensor(state, name, shape):
    import torch

    value = state.get(name)
    if (not isinstance(value, torch.Tensor) or value.shape != shape
            or value.dtype != torch.float32 or not torch.isfinite(value).all()):
        raise ValueError(f"Invalid actor tensor {name}")
    return value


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
        indices = (0, 3, 5, 7) if self.sawyer else (0, 2)
        widths = [39, *config["hidden_sizes"], 4]
        names = [f"backbone.{i}" for i in indices] + ["fc_mean"]
        self.layers = [(checked_tensor(state, name + ".weight", (out, inp)),
                        checked_tensor(state, name + ".bias", (out,)))
                       for name, inp, out in zip(names, widths, widths[1:])]
        if self.sawyer:
            self.norm = (checked_tensor(state, "backbone.1.weight", (256,)),
                         checked_tensor(state, "backbone.1.bias", (256,)))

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
    """Bind the selected Lab-v3 task head once, independent of curriculum order."""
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
            raise ValueError("BC requires a Lab-v3 data_contract")
        trained = metadata.get("training_datasets")
        if "training_datasets" in metadata and (not isinstance(trained, dict) or task not in trained):
            raise ValueError(f"No training data recorded for BC head {task}")
        if len(order) > 1 and "task_contracts" not in data:
            raise ValueError("Multi-head BC requires per-task Lab-v3 contracts")
        check_training(cfg, data["task_contracts"].get(task) if "task_contracts" in data else data)
        state = payload["state_dict"]
        for name, bound in (("action_low", -1), ("action_high", 1)):
            if not torch.all(checked_tensor(state, name, (4,)) == bound):
                raise ValueError("BC action bounds must be [-1, 1]")

        def layer(prefix, out, inp):
            return (checked_tensor(state, prefix + ".weight", (out, inp)),
                    checked_tensor(state, prefix + ".bias", (out,)))

        self.layers = [layer(f"shared_network.{i}", width, 39 if i == 0 else width)
                       for i in (0, 3, 5, 7)]
        self.norm = tuple(checked_tensor(state, "shared_network.1." + part, (width,))
                          for part in ("weight", "bias"))
        self.output = layer(f"mean_heads.{self.head}", 4, width)
        if "parity" in metadata:
            parity = metadata["parity"]
            rows = checked_tensor(parity, "observations", (8, 39))
            expected = checked_tensor(parity["actions"], task, (8, 4))
            actual = np.stack([self.act(row.numpy()) for row in rows])
            if not np.allclose(actual, expected.numpy(), atol=1e-5, rtol=0):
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
    import torch

    path = Path(checkpoint).resolve()
    if path.parent.parent == ROOT / "experts" and path.name == "best.pt":
        manifest = json.loads((ROOT / "experts/manifest.json").read_text())
        record = manifest.get(cfg["task"])
        if not record or path.parent.name != cfg["task"]:
            raise ValueError(f"Bundled Expert task mismatch: {path}")
        if hashlib.sha256(path.read_bytes()).hexdigest() != record["checkpoint_sha256"]:
            raise ValueError(f"Bundled Expert checksum mismatch: {path}")
    payload = torch.load(checkpoint, map_location="cpu", weights_only=True)
    if not isinstance(payload, dict):
        raise ValueError("Expected a SAC Expert or BC checkpoint")
    try:
        if payload.get("kind") == BC_KIND:
            return BCPolicy(cfg, payload)
        if "kind" not in payload and "policy" in payload:
            raise ValueError("Training snapshot lacks a deployable task order and Lab-v3 contracts. "
                             "Use save_panda_policy after Panda BC training.")
        if "kind" not in payload and "actor" in payload:
            return SACExpert(cfg, payload)
    except (AttributeError, KeyError, TypeError) as exc:
        raise ValueError(f"Incomplete policy checkpoint: {exc}") from exc
    raise ValueError("Unsupported policy checkpoint format")


class LabPolicy:
    def __init__(self, task, *, mock=False, checkpoint=None):
        if mock == (checkpoint is not None):
            raise ValueError("Select exactly one of mock or checkpoint")
        cfg = load_task(task)
        self.task = task
        self.closed = cfg["gripper_mode"] == "fixed_closed"
        if not mock and task == "reach" and Path(checkpoint).is_dir():
            from .policy import CubePolicy, LAB_REACH_TASK
            self.actor = CubePolicy(Path(checkpoint), expected_task=LAB_REACH_TASK)
            self.source = "native_sac"
        else:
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
        action = self._raw(observation) if self.source == "mock" else self.act(observation)
        result = lab_action_preview(self.task, action, observation[:3])
        if self.source == "bc":
            result["task_id"] = self.actor.head
        return dict(task=self.task, source=self.source, execution_disabled=True, **result)


def check_checkpoint(task, path):
    if not path.is_file() and not (task == "reach" and (path / "manifest.json").is_file()):
        raise ValueError(f"Missing policy for {task} at {path}")
    model = LabPolicy(task, checkpoint=path)
    model.act(np.zeros(39, dtype=np.float32))
    return model.metadata
