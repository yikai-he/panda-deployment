"""Offline preview execution for cross-project checks."""
import numpy as np

from panda_deployment.lab_tasks import CONTROL, DYNAMIC_TASKS
from panda_deployment.perception.task_observation import vector3
from panda_deployment.action_adapter import checked_action


class MockExecutor:
    """Ideal TCP following on a virtual 8 Hz clock. Objects remain externally supplied."""

    def __init__(self, task, tcp_base_m, width_m):
        self.task = task
        self.tcp = vector3(tcp_base_m)
        self.width = width_m
        self.tick = 0

    @property
    def time_ns(self):
        return self.tick * (1_000_000_000 // CONTROL["control_freq"])

    def step(self, preview):
        if (preview.get("task") != self.task or preview.get("execution_disabled") is not True
                or self.tick >= CONTROL["horizon"]):
            raise ValueError("Invalid preview or exhausted horizon")
        action = checked_action(np.asarray(preview["masked_action"], float))
        if self.task not in DYNAMIC_TASKS and action[3] != 1:
            raise ValueError("Fixed gripper required")
        self.tcp = vector3(preview["target_tcp_base_m"]).copy()
        self.width = float(.085 * (1 - action[3]) / 2)
        self.tick += 1
