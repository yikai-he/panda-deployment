"""Button success depends on signed cap depth."""

SCORED_XYZ = slice(4, 7)


def training_goal(task, layout):
    return dict(activation_depth_m=layout["layouts"][task]["activation_depth"])


def reached(episode, diff, distance, eps):
    return diff[2] <= eps


def validate_layout(task, layout):
    home = layout["home"]
    spec, measured = layout["layouts"][task], layout.get("measured")
    if (home.get("jaw_axis_base") != [1, 0, 0]
            or spec.get("geometry_version") != "button-real-geometry-v2"
            or spec.get("placement_version") != "button-front-v3"
            or spec.get("xy") != [.61, -.038] or spec.get("spread") != [.02, .12]
            or spec.get("yaw_half_range_deg") != 8 or spec.get("activation_depth") != .015
            or not isinstance(measured, dict) or measured.get("button_base") != [.16] * 3
            or measured.get("button_gap") != .05 or measured.get("button") != [.065, .065, .02]
            or measured.get("button_stroke") != .04):
        raise ValueError("Expected Button fixed closed +X, real-v2 geometry and front-v3 placement")
