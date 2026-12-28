"""Window Close two-endpoint geometry in robot Base, metres."""
import numpy as np

from .policy import LAB_WORLD_FROM_BASE
from .lab_tasks import DYNAMIC_TCP_BOUNDS, DYNAMIC_TCP_TARGET_MARGIN_M
from .perception.task_observation import vector3


def placement(opened, closed, offset_z):
    opened, closed = vector3(opened), vector3(closed)
    delta = closed - opened
    stroke = float(np.linalg.norm(delta[:2]))
    if stroke < 1e-6:
        raise ValueError("No horizontal window travel")
    direction = np.r_[delta[:2] / stroke, 0.]
    yaw = float(np.degrees(np.arctan2(direction[1], direction[0])))
    markers = np.array([opened, closed]) - [0., 0., offset_z]
    low, high = np.array(DYNAMIC_TCP_BOUNDS)
    margins = np.minimum(np.minimum(opened, closed) - low, high - np.maximum(opened, closed))
    issues = []
    # Fixture plausibility checks, separate from the 25 mm success criterion.
    if abs(stroke - .080) > .015 + 1e-8:
        issues.append("Expected initial opening 80 +/-15 mm")
    if abs(delta[2]) > .008 + 1e-8 or np.max(abs(markers[:, 2] - .220)) > .015 + 1e-8:
        issues.append("Check red marker height (220 +/-15 mm, endpoint difference <=8 mm)")
    if abs(yaw) > 5. + 1e-8:
        issues.append("Expected closing direction along Base +X (+/-5 deg)")
    if abs(closed[0] - .605) > .027 or abs(closed[1] + .167) > .014:
        issues.append("Check closed handle near Base (605, -167) mm")
    if np.min(margins) < DYNAMIC_TCP_TARGET_MARGIN_M - 1e-8:
        issues.append("Handle endpoint outside buffered TCP workspace")
    message = (f"Window close: travel {stroke*1000:.1f} mm, Base yaw {yaw:+.1f} deg, "
               f"handle Z {opened[2]*1000:.1f} mm (training 180 mm). "
               + (" | ".join(issues) if issues else "Endpoint checks passed."))
    return dict(message=message, issues=issues, stroke_m=stroke, closing_yaw_deg=yaw,
                opening_axis_base=(-direction).tolist(), closing_axis_base=direction.tolist(),
                open_marker_base_m=markers[0].tolist(), closed_marker_base_m=markers[1].tolist(),
                tcp_margins_mm=(margins * 1000).tolist())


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
    projection = float(delta @ vector3(setup["placement"]["closing_axis_base"]))
    return dict(observation=obs.tolist(), prediction=prediction,
                first_delta_along_close_mm=projection * 1000, requests_sent=False,
                setup_valid=setup["setup_valid"], placement=setup["placement"])
