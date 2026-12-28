"""Shared policy frames, control timing and inference primitives."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .lab_tasks import CLOSED_OFFSET, CONTROL, LAB_POLICY_IDS
from .control_protocol import POLICY_HZ, PUSH_TASK, REACH_TASK, LAB_REACH_TASK

TASK = PUSH_TASK
LAYERS = (39, 256, 256, 4)
TRAINING_TARGET_MIN_M = (-0.5, 0.35, 0.019)
TRAINING_TARGET_MAX_M = (0.5, 1.0, 0.5)


@dataclass(frozen=True)
class TaskControl:
    policy_hz: int
    xyz_scale_m: float
    reference: str

    @property
    def period_ns(self) -> int:
        return 1_000_000_000 // self.policy_hz


_TASK_CONTROLS = {
    PUSH_TASK: TaskControl(POLICY_HZ, 0.005, "previous_target"),
    **dict.fromkeys(LAB_POLICY_IDS.values(), TaskControl(CONTROL["control_freq"], CONTROL["scale"], CONTROL["reference"])),
    REACH_TASK: TaskControl(8, 0.1, "measured"),
}


def task_control(task: str) -> TaskControl:
    if not isinstance(task, str) or task not in _TASK_CONTROLS:
        raise ValueError(f"unsupported Panda policy task: {task!r}")
    return _TASK_CONTROLS[task]


LAB_WORLD_FROM_BASE = ((0, -1, 0, 0), (1, 0, 0, .16), (0, 0, 1, 0), (0, 0, 0, 1))
LAB_GRIPPER_ACTION = 1.0


def check_lab_reach_frames(config):
    """Fixed virtual TCP expressed in the MA EE, not in the simulated palm."""
    world = np.asarray(config["calibration"]["T_policy_world_base"], dtype=float)
    if world.shape != (4, 4) or not np.allclose(world, LAB_WORLD_FROM_BASE, atol=1e-8, rtol=0):
        raise ValueError("lab-v3 requires the MA policy world frame")
    state = config["robot_state"]
    if state["source"] == "ros1":
        offset = np.asarray(state.get("tcp_offset_ee_m"), dtype=float)
        if offset.shape != (3,) or not np.allclose(offset, CLOSED_OFFSET, atol=1e-8, rtol=0):
            raise ValueError("lab-v3 requires the closed pad midpoint offset in EE coordinates")
    if config.get("canonicalize_cube_orientation", False) is not False:
        raise ValueError("lab-v3 preserves cube orientation")


def checked_observation(observation: np.ndarray) -> np.ndarray:
    if observation.shape != (39,) or observation.dtype != np.float32 or not np.isfinite(observation).all():
        raise ValueError("expected a finite float32 observation of shape (39,)")
    return observation


def checked_action(action: np.ndarray) -> np.ndarray:
    if action.shape != (4,) or not np.isfinite(action).all() or np.any(np.abs(action) > 1):
        raise ValueError("expected a finite action of shape (4,) within [-1, 1]")
    return action


def evaluate_mean(torch, layers: list, observation: np.ndarray, task=None) -> np.ndarray:
    with torch.inference_mode():
        value = torch.from_numpy(checked_observation(observation))
        for weight, bias in layers[:-1]:
            value = torch.relu(torch.nn.functional.linear(value, weight, bias))
        value = torch.nn.functional.linear(value, *layers[-1])
        action = checked_action(torch.tanh(value).numpy())
        if task == LAB_REACH_TASK:
            action[3] = LAB_GRIPPER_ACTION  # Native lab-v3 Actor.execute masks the fourth output.
        return action
