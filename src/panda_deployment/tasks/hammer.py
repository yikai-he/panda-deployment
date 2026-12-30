"""Hammer measures the nail disk along the calibrated drive axis."""

SCORED_XYZ = slice(11, 14)
XY_MM = (435, 595, -148, 72)


def training_goal(task, layout):
    return dict(nail_target_m=layout["unconfirmed"]["nail"]["target"])


def reached(episode, diff, distance, eps):
    return None if episode.axis is None else diff @ episode.axis >= -eps


def validate_layout(task, layout):
    spec = layout["layouts"][task]
    tool = layout.get("unconfirmed", {}).get("hammer", {})
    if (spec.get("placement_version") != "real-v2"
            or spec.get("nail_xy") != [.3575, .115] or spec.get("nail_half_range_m") != [.0225, .020]
            or tool.get("head_y") != .075 or tool.get("grasp_shift") != 0 or tool.get("grip_y") != 0):
        raise ValueError("Expected Hammer Real V2 with a centered grip and 75 mm head offset")
