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
