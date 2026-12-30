"""Shared window geometry and direction-specific goal rules."""

SCORED_XYZ = slice(4, 7)
START_XYZW = (0., 0., 2**-.5, 2**-.5)
SIM_XYZW = (0., 0., .3826834323650898, .9238795325112867)
XY_MM = {
    "window_open": (505, 545, 81, 101),
    "window_close": (498, 552, -181, -153),
}


def training_goal(task, layout):
    stroke = layout["estimated"]["window_stroke"]
    spec = layout["layouts"][task]
    if task == "window_close":
        return dict(stroke_m=stroke, endpoint_m=0, initial_open_m=spec["initial_open_m"],
                    success_opening_m=spec["success_opening_m"])
    return dict(stroke_m=stroke, endpoint_m=spec["target_travel_m"],
                success_opening_m=spec["success_opening_m"])


def reached(episode, diff, distance, eps):
    if episode.task == "window_open" and episode.axis is not None:
        opening = episode.spec["endpoint_m"] + float(diff @ episode.axis)
        return opening + eps >= episode.spec["success_opening_m"]
    return distance <= episode.radius + eps


def validate_layout(task, layout, contract):
    home = layout["home"]
    spec = layout["layouts"][task]
    if (home.get("jaw_axis_base") != [0, 1, 0] or spec.get("opening_sign") != 1
            or spec.get("yaw_half_range_deg") != 5 or spec.get("handle_center_z") != .180
            or spec.get("red_offset_z") != .040 or layout.get("estimated", {}).get("window_stroke") != .205):
        raise ValueError("Expected Window Push V3 Jaw90 geometry")
    if task == "window_open":
        if (contract.get("reward") != "window-open-push-v3" or spec.get("yaw") != 0
                or spec.get("xy") != [.565, .162] or spec.get("target_travel_m") != .130
                or spec.get("success_opening_m") != .100):
            raise ValueError("Expected Window Open Push V3 and 130 mm outward travel")
    elif (contract.get("reward") != "window-close-push-v3" or spec.get("yaw") != 3.141592653589793
          or spec.get("xy") != [.565, -.238] or spec.get("initial_open_m") != .080
          or spec.get("success_opening_m") != .025):
        raise ValueError("Expected Window Close Push V3 Jaw90 and 80 mm initial opening")
