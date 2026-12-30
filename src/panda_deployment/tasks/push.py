"""Push Cube and Push Cuboid share the displacement and height rules."""

SCORED_XYZ = slice(4, 7)
PUSH_HEIGHT_M = .005


def training_goal(task, layout):
    spec = layout["layouts"][task]
    x, y = spec["direction"]
    return dict(delta_base_m=[x * spec["distance"], y * spec["distance"], 0], radius_m=spec["radius"])


def reached(episode, diff, distance, eps):
    return distance <= episode.radius + eps and abs(diff[2]) < PUSH_HEIGHT_M
