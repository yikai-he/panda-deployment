"""Window fixture geometry in robot Base, metres."""
import numpy as np

from .policy import LAB_WORLD_FROM_BASE
from .lab_tasks import DYNAMIC_TCP_BOUNDS, DYNAMIC_TCP_TARGET_MARGIN_M
from .perception.task_observation import vector3


def _margins(start, target, issues):
    low, high = np.array(DYNAMIC_TCP_BOUNDS)
    margins = np.minimum(np.minimum(start, target) - low, high - np.maximum(start, target))
    if np.min(margins) < DYNAMIC_TCP_TARGET_MARGIN_M - 1e-8:
        issues.append("Handle endpoint outside buffered TCP workspace")
    return (margins * 1000).tolist()


def placement(task, start, target, offset_z):
    """Only the starting handle is observed. Both fixtures assume motion along Base +X."""
    start, target = vector3(start), vector3(target)
    marker = start - [0., 0., offset_z]
    issues = []
    if task == "window_open":
        if abs(start[0] - .525) > .020 + 1e-8 or abs(start[1] - .091) > .010 + 1e-8:
            issues.append("Closed handle outside training XY range around (525, 91) mm")
        fields = dict(opening_axis_base=[1., 0., 0.], closed_marker_base_m=marker.tolist())
        initial = "fully closed"
    elif task == "window_close":
        if abs(start[0] - .525) > .027 + 1e-8 or abs(start[1] + .167) > .014 + 1e-8:
            issues.append("Expected handle near Base (525, -167) mm at 80 mm opening")
        fields = dict(closing_axis_base=[1., 0., 0.], open_marker_base_m=marker.tolist())
        initial = "80 mm open"
    else:
        raise ValueError(f"Unknown window task {task}")
    if abs(start[2] - .180) > .015 + 1e-8 or abs(marker[2] - .220) > .015 + 1e-8:
        issues.append("Check handle and red marker heights (180 and 220 +/-15 mm)")
    margins = _margins(start, target, issues)
    message = (f"{task}: assuming {initial} and Base +X, start XYZ mm {(start*1000).round(1).tolist()}, "
               f"target XYZ mm {(target*1000).round(1).tolist()}. "
               + (" | ".join(issues) if issues else "Placement checks passed."))
    return dict(message=message, issues=issues, target_base_m=target.tolist(),
                target_travel_m=float(target[0] - start[0]), tcp_margins_mm=margins, **fields)


def first_prediction(setup, model):
    """Static first observation, with literal zeros for window orientation."""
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
