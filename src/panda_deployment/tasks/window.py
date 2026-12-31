"""Shared window geometry and direction-specific goal rules."""

SCORED_XYZ = slice(4, 7)
START_XYZW = (0., 0., 2**-.5, 2**-.5)
SIM_XYZW = (0., 0., .3826834323650898, .9238795325112867)
START_MESSAGE = {
    "window_open": "WINDOW OPEN: start FULLY CLOSED. Rail must follow Base +X. Hold still.",
    "window_close": "WINDOW CLOSE: start 80 mm OPEN. Closing must follow Base +X. Hold still.",
}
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


# Load vision dependencies only on the workstation, after task registration.
def _margins(start, target, issues):
    import numpy as np
    from ..lab_tasks import DYNAMIC_TCP_BOUNDS, DYNAMIC_TCP_TARGET_MARGIN_M

    low, high = np.array(DYNAMIC_TCP_BOUNDS)
    margins = np.minimum(np.minimum(start, target) - low, high - np.maximum(start, target))
    if np.min(margins) < DYNAMIC_TCP_TARGET_MARGIN_M - 1e-8:
        issues.append("Handle endpoint outside buffered TCP workspace")
    return (margins * 1000).tolist()


def placement(task, start, target, offset_z):
    """Only the starting handle is observed. Both fixtures assume motion along Base +X."""
    from ..lab_tasks import xy_placement
    from ..perception.task_observation import vector3

    start, target = vector3(start), vector3(target)
    marker = start - [0., 0., offset_z]
    issues = []
    if task == "window_open":
        fields = dict(opening_axis_base=[1., 0., 0.], closed_marker_base_m=marker.tolist())
        initial = "fully closed"
    elif task == "window_close":
        fields = dict(closing_axis_base=[1., 0., 0.], open_marker_base_m=marker.tolist())
        initial = "80 mm opening"
    else:
        raise ValueError(f"Unknown window task {task}")
    if abs(start[2] - .180) > .015 + 1e-8 or abs(marker[2] - .220) > .015 + 1e-8:
        issues.append("Check handle and red marker heights (180 and 220 +/-15 mm)")
    margins = _margins(start, target, issues)
    report = xy_placement(task, start)
    message = (f"{report['message']} {task}: assuming {initial} and Base +X, start XYZ mm {(start*1000).round(1).tolist()}, "
               f"target XYZ mm {(target*1000).round(1).tolist()}. "
               + (" | ".join(issues) if issues else "Height and TCP margins passed."))
    report.update(message=message, issues=issues, target_base_m=target.tolist(),
                  target_travel_m=float(target[0] - start[0]), tcp_margins_mm=margins, **fields)
    return report


def first_prediction(setup, model):
    """Static first observation, with literal zeros for window orientation."""
    import numpy as np
    from ..action_adapter import LAB_WORLD_FROM_BASE
    from ..perception.task_observation import vector3

    world = np.asarray(LAB_WORLD_FROM_BASE)
    current = np.zeros(18, dtype=np.float32)
    current[:3] = (world @ np.r_[vector3(setup["tcp_base_m"]), 1])[:3]
    current[3] = setup["width_m"] / .085
    handle = setup["initial"]["window_handle_marker"]["position_base_m"]
    current[4:7] = (world @ np.r_[vector3(handle), 1])[:3]
    obs = np.r_[current, current, vector3(setup["goal_world_m"])].astype(np.float32)
    prediction = model.predict(obs)
    if prediction["execution_disabled"] is not True:
        raise ValueError("Expected read-only policy")
    delta = vector3(prediction["requested_delta_base_m"])
    axis = "opening" if setup["task"] == "window_open" else "closing"
    projection = float(delta @ vector3(setup["placement"][axis + "_axis_base"]))
    return dict(observation=obs.tolist(), prediction=prediction,
                **({"first_delta_along_open_mm": projection * 1000} if axis == "opening" else
                   {"first_delta_along_close_mm": projection * 1000}), requests_sent=False,
                setup_valid=setup["setup_valid"], placement=setup["placement"])


def configure_goal(episode, data, world_camera, nail):
    # Older recordings requested two-endpoint capture.
    if episode.mode == "capture":
        episode.mode = "auto"
    episode.radius = .008 if episode.task == "window_open" else episode.spec.get("success_opening_m")
    if episode.mode == "auto":
        episode.axis = episode.world_base[:3, 0].copy()


def restore_axis(episode, reference):
    import numpy as np
    from ..perception.task_observation import vector3

    if episode.task == "window_open":
        axis = vector3(reference["placement"]["opening_axis_base"])
        if not np.isclose(np.linalg.norm(axis), 1):
            raise ValueError("Invalid reference opening axis")
        episode.axis = episode.world_base[:3, :3] @ axis


def auto_goal(episode, point):
    travel = episode.spec["endpoint_m" if episode.task == "window_open" else "initial_open_m"]
    return point + travel * episode.axis


def setup_report(setup, primary, goal):
    offset = setup.builder.window_handle_offset_z_m
    if not offset or setup.episode.mode != "auto":
        return {}
    report = placement(setup.episode.task, primary["position_base_m"], goal, offset)
    return dict(placement=report, setup_valid=not report["issues"])
