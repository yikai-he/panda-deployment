"""Deterministic CPU inference for single-task Panda SAC artifacts."""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .control_protocol import POLICY_HZ, PUSH_TASK, REACH_TASK, LAB_REACH_TASK, REACH_TASKS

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
    LAB_REACH_TASK: TaskControl(8, 0.020, "measured"),
    REACH_TASK: TaskControl(8, 0.1, "measured"),
}


def task_control(task: str) -> TaskControl:
    if not isinstance(task, str) or task not in _TASK_CONTROLS:
        raise ValueError(f"unsupported Panda policy task: {task!r}")
    return _TASK_CONTROLS[task]


LAB_WORLD_FROM_BASE = ((0, -1, 0, 0), (1, 0, 0, .16), (0, 0, 1, 0), (0, 0, 0, 1))
LAB_TCP_OFFSET_EE_M = (0, 0, -.0792245)


def check_lab_reach_frames(config):
    """Fixed virtual TCP expressed in the MA EE, not in the simulated palm."""
    world = np.asarray(config["calibration"]["T_policy_world_base"], dtype=float)
    if world.shape != (4, 4) or not np.allclose(world, LAB_WORLD_FROM_BASE, atol=1e-8, rtol=0):
        raise ValueError("lab-v3 requires the MA policy world frame")
    state = config["robot_state"]
    if state["source"] == "ros1":
        offset = np.asarray(state.get("tcp_offset_ee_m"), dtype=float)
        if offset.shape != (3,) or not np.allclose(offset, LAB_TCP_OFFSET_EE_M, atol=1e-8, rtol=0):
            raise ValueError("lab-v3 requires the MA virtual TCP in EE coordinates")
    if config.get("canonicalize_cube_orientation", False) is not False:
        raise ValueError("lab-v3 preserves cube orientation")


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
        expected = dict(
            physical_contract="lab-v3-ma-cartesian-1", task="reach", home="ma-cartesian-open-070",
            robot="Panda+Robotiq-2F85", simulator="ManiSkill-PhysX", observation_dim=39, action_dim=4,
            reference=control.reference, action_scale=control.xyz_scale_m, control_freq=control.policy_hz,
            sim_freq=200, substeps=25, horizon=200, normalization="none",
            policy_tcp="fixed-open", task_tcp="fixed-open", policy_tcp_parent="robotiq_arg2f_base_link",
            policy_tcp_offset_m=[0, 0, .130324], dynamic_compensation=False,
            observation="lab-world-18,previous18,goal3",
            frame="world-virtual-xyz,width/0.085,obj1-xyz-xyzw,obj2-xyz-xyzw",
            action="normalized-world-delta-masked-gripper-v1", gripper_mode="fixed_open",
            action_mask=[1, 1, 1, 0], fixed_action=[0, 0, 0, -1],
        )
        layout = contract.get("layout")
        if not isinstance(layout, dict):
            raise ValueError("missing lab-v3 Reach layout")
        if (any(contract.get(key) != value for key, value in expected.items())
                or layout["control"] != dict(sim_freq=200, control_freq=8, scale=.02, horizon=200, reference="measured")
                or layout["home"]["tcp"] != [.435, -.038, .0697755]
                or layout["home"]["id"] != expected["home"]
                or layout["home"]["ee_base"] != [.435, -.038, .149]
                or layout["home"]["ee_xyzw"] != [0, 0, 0, 1]
                or contract["palm_world_wxyz"] != [0, -.3826834323650898, .9238795325112867, 0]
                or layout["home"]["palm_world_wxyz"] != contract["palm_world_wxyz"]
                or layout["layouts"]["reach"]["radius"] != .035
                or layout["gripper_mode"]["reach"] != "fixed_open"):
            raise ValueError("unsupported lab-v3 Reach contract")
        return dict(task=LAB_REACH_TASK, backend="maniskill-physx", home=contract["home"],
                    reference=control.reference, action_scale=control.xyz_scale_m,
                    control_freq=control.policy_hz, sim_freq=200, horizon=200)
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


def evaluate_mean(torch, layers: list, observation: np.ndarray, task=None) -> np.ndarray:
    with torch.inference_mode():
        value = torch.from_numpy(checked_observation(observation))
        for weight, bias in layers[:-1]:
            value = torch.relu(torch.nn.functional.linear(value, weight, bias))
        value = torch.nn.functional.linear(value, *layers[-1])
        action = checked_action(torch.tanh(value).numpy())
        if task == LAB_REACH_TASK:
            action[3] = -1.0  # Native lab-v3 Actor.execute masks the fourth output.
        return action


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
        if self.task in REACH_TASKS and sha256_file(path / "parity.npz") != self.metadata["parity_sha256"]:
            raise ValueError("policy parity digest mismatch")

        import torch

        self.torch = torch
        self.layers = load_mean_layers(weights, torch)

    def act(self, observation: np.ndarray) -> np.ndarray:
        return evaluate_mean(self.torch, self.layers, observation, self.task)
