"""Reach termination diagnostics, with no device or live ROS."""
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from panda_deployment.perception.transforms import transform_point
from panda_deployment.diagnostics import EpisodeDiagnostics

from scripts import panda_hardware_controller as hc


def test_lab_goal_is_geometry_only():
    d = EpisodeDiagnostics()
    d.geometry_adapter = hc.load_preview_adapter(
        Path(__file__).resolve().parents[1] / "configs/policy_reach_lab_v3.example.yaml")
    d.begin("a", 0, "action-task", hc.LAB_REACH_TASK, 1, None)
    a = d.geometry_adapter
    a.diagnostic_goal_world_m = transform_point(a.world_from_base, (.4, 0, .1)).tolist()
    sample = NS(robot_time_ms=12, robot_mode="Idle", ee_position_base_m=(.4, 0, .1 + a.tcp_offset_in_ee[2]),
                ee_quaternion_base_xyzw=(1,0,0,0))
    d.endpoint(sample)
    life = d.lifecycle("stop_requested")
    assert life["idle_geometry"]["inside_radius"]
    assert life["idle_geometry"]["distance_m"] == pytest.approx(0)
    assert life["local_radius_m"] == .05
    assert life["task_success"] is None
    d.begin("b", 0, "action-task", hc.LAB_REACH_TASK, 2, None)
    a.diagnostic_goal_world_m = None
    d.endpoint(sample)
    assert d.endpoint_geometry is None
