"""Reach uses TCP distance to the target above the cube."""

SCORED_XYZ = slice(0, 3)
RADIUS_M = .05
XY_MM = (485, 615, -88, 12)


def training_goal(task, layout):
    return dict(radius_m=layout["layouts"][task]["radius"])


def reached(episode, diff, distance, eps):
    return distance <= episode.radius + eps


def validate_layout(task, layout):
    if layout["layouts"][task].get("radius") != RADIUS_M:
        raise ValueError("Invalid Reach success radius")


def configure_goal(episode, data, world_camera, nail):
    import math

    episode.distances.update(minimum_tcp_distance_m=None, last_tcp_distance_m=None)
    if episode.mode != "auto":
        return
    height = float(data.get("reach_height_m", .15))
    if not .08 <= height <= .25:
        raise ValueError("Reach height outside [0.08, 0.25] m")
    if data.get("table_z_base_m") is None:
        raise ValueError("Missing measured table height")
    episode.z = float(data["table_z_base_m"]) + height
    if not math.isfinite(episode.z):
        raise ValueError("Missing measured table height")


def auto_goal(episode, point):
    import numpy as np

    return np.r_[point[:2], episode.z]


def check_goal(goal):
    import numpy as np
    from ..franky_motion import Limits

    low, high = Limits.lab_task("reach").tcp_workspace
    if not (np.all(goal >= low) and np.all(goal <= high)):
        raise ValueError(f"Reach goal {goal.tolist()} outside Base TCP workspace {low} to {high}. "
                         "Reposition the cube and restart Policy.")


def setup_report(setup, primary, goal):
    from ..lab_tasks import xy_placement

    return dict(placement=xy_placement(setup.episode.task, primary["position_base_m"]))
