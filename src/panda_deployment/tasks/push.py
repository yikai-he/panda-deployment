"""Push Cube and Push Cuboid share the displacement and height rules."""

SCORED_XYZ = slice(4, 7)
PUSH_HEIGHT_M = .005


def training_goal(task, layout):
    spec = layout["layouts"][task]
    x, y = spec["direction"]
    return dict(delta_base_m=[x * spec["distance"], y * spec["distance"], 0], radius_m=spec["radius"])


def reached(episode, diff, distance, eps):
    return distance <= episode.radius + eps and abs(diff[2]) < PUSH_HEIGHT_M


def configure_goal(episode, data, world_camera, nail):
    episode.push_delta = episode.spec.get("delta_base_m")


def auto_goal(episode, point):
    return point + episode.world_base[:3, :3] @ episode.push_delta


def apply_live_distance(episode):
    """Apply the live default only to automatic cuboid trials."""
    import os

    mm = os.getenv("PANDA_PUSH_DISTANCE_MM")
    if mm is None:
        if episode.task != "push_cuboid" or episode.mode != "auto":
            return
        mm = "150"
    if episode.task != "push_cuboid" or episode.mode != "auto" or episode.goal is not None:
        raise ValueError("PANDA_PUSH_DISTANCE_MM requires an unfrozen automatic push_cuboid goal")
    if mm not in ("150", "200"):
        raise ValueError("PANDA_PUSH_DISTANCE_MM must be 150 or 200")
    episode.push_delta = [int(mm) / 1000, 0., 0.]


def push_placement(primary):
    """Advisory only. Use the Push expert's initial distribution in Base."""
    import numpy as np
    from ..perception.symmetry import BOX_ROTATIONS, upright_rotation

    x, y = np.asarray(primary["position_base_m"])[:2] * 1000
    rotation = upright_rotation(np.asarray(primary["rotation_base"]), np.eye(3), BOX_ROTATIONS["cuboid"])
    yaw = float(np.degrees(np.arctan2(-rotation[0, 1], rotation[1, 1])))
    dx, dy = 530 - x, -38 - y
    inside = bool(abs(dx) <= 5 and abs(dy) <= 20 and abs(yaw) <= 5)
    label = "In training range" if inside else "WARNING outside training range"
    message = (f"{label}. Base XY ({x:.1f}, {y:.1f}) mm, yaw {yaw:+.1f} deg. "
               "Training X 525..535, Y -58..-18 mm, long edge along Base Y (+/-5 deg).")
    if not inside:
        message += (f" To center, shift object by Base X {dx:+.1f}, Y {dy:+.1f} mm. "
                    "Restart policy after repositioning.")
    return dict(in_training_range=inside, base_xy_mm=[x, y], yaw_deg=yaw,
                shift_to_center_mm=[dx, dy], message=message)


def setup_report(setup, primary, goal):
    episode = setup.episode
    if episode.task != "push_cuboid":
        return {}
    report = {}
    if episode.mode == "auto":
        distance = round(episode.push_delta[0] * 1000)
        training = round(episode.spec["delta_base_m"][0] * 1000)
        report.update(push_distance_mm=distance, training_push_distance_mm=training)
        print(f"Push goal Base +X {distance} mm (training {training} mm)", flush=True)
    report["placement"] = push_placement(primary)
    return report
