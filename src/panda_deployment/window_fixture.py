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


def opening_placement(closed, target, offset_z):
    """Single closed handle observation. Rail direction and stroke are not measured."""
    closed, target = vector3(closed), vector3(target)
    marker = closed - [0., 0., offset_z]
    issues = []
    if abs(closed[0] - .525) > .020 + 1e-8 or abs(closed[1] - .091) > .010 + 1e-8:
        issues.append("Closed handle outside training XY range around (525, 91) mm")
    if abs(closed[2] - .180) > .015 + 1e-8 or abs(marker[2] - .220) > .015 + 1e-8:
        issues.append("Check handle and red marker heights (180 and 220 +/-15 mm)")
    margins = _margins(closed, target, issues)
    message = (f"Window open: assuming Base +X, closed XYZ mm {(closed*1000).round(1).tolist()}, "
               f"target XYZ mm {(target*1000).round(1).tolist()}. "
               + (" | ".join(issues) if issues else "Placement checks passed."))
    return dict(message=message, issues=issues, target_base_m=target.tolist(),
                target_travel_m=float(target[0] - closed[0]), opening_axis_base=[1., 0., 0.],
                closed_marker_base_m=marker.tolist(), tcp_margins_mm=margins)


def placement(opened, closed, offset_z):
    """Window Close uses the measured pair of endpoints."""
    opened, closed = vector3(opened), vector3(closed)
    delta = closed - opened
    stroke = float(np.linalg.norm(delta[:2]))
    if stroke < 1e-6:
        raise ValueError("No horizontal window travel")
    direction = np.r_[delta[:2] / stroke, 0.]
    yaw = float(np.degrees(np.arctan2(direction[1], direction[0])))
    markers = np.array([opened, closed]) - [0., 0., offset_z]
    issues = []
    if abs(delta[2]) > .008 + 1e-8 or np.max(abs(markers[:, 2] - .220)) > .015 + 1e-8:
        issues.append("Check red marker height (220 +/-15 mm, endpoint difference <=8 mm)")
    if abs(stroke - .080) > .015 + 1e-8:
        issues.append("Expected initial opening 80 +/-15 mm, not full travel")
    if abs(yaw) > 5. + 1e-8:
        issues.append("Expected closing direction along Base +X (+/-5 deg)")
    if abs(closed[0] - .605) > .027 or abs(closed[1] + .167) > .014:
        issues.append("Check closed handle near Base (605, -167) mm")
    margins = _margins(opened, closed, issues)
    message = (f"Window close: measured travel {stroke*1000:.1f} mm, Base yaw {yaw:+.1f} deg, "
               f"handle Z {opened[2]*1000:.1f} mm, target XYZ mm {(closed*1000).round(1).tolist()}. "
               + (" | ".join(issues) if issues else "Endpoint checks passed."))
    return dict(message=message, issues=issues, stroke_m=stroke, target_base_m=closed.tolist(),
                closing_yaw_deg=yaw, opening_axis_base=(-direction).tolist(), closing_axis_base=direction.tolist(),
                open_marker_base_m=markers[0].tolist(), closed_marker_base_m=markers[1].tolist(),
                tcp_margins_mm=margins)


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
