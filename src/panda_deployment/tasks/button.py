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


def configure_goal(episode, data, world_camera, nail):
    if episode.mode == "auto":
        episode.press_offset = [0, 0, episode.spec["activation_depth_m"]]


def auto_goal(episode, point):
    return point - episode.press_offset


def button_placement(primary, goal, layout=None):
    """Report the Lab training distribution separately from TCP target limits."""
    import numpy as np
    from ..lab_tasks import DYNAMIC_TCP_BOUNDS, DYNAMIC_TCP_TARGET_MARGIN_M
    from ..perception.symmetry import BOX_ROTATIONS, upright_rotation
    from ..perception.task_observation import vector3

    point = vector3(primary["position_base_m"])
    x, y = point[:2] * 1000
    rotation = upright_rotation(np.asarray(primary["rotation_base"]), np.eye(3), BOX_ROTATIONS["button_cap"])
    yaw = float(np.degrees(np.arctan2(rotation[1, 0], rotation[0, 0])))
    # Without a checkpoint (setup-only), use the deployed front-v3 reference.
    layout = layout or {}
    cx, cy = np.asarray(layout.get("xy", [.610, -.038])) * 1000
    sx, sy = np.asarray(layout.get("spread", [.020, .120])) * 1000
    angle = layout.get("yaw_half_range_deg", 8)
    dx, dy = cx - x, cy - y
    inside = bool(abs(dx) <= sx + 1e-8 and abs(dy) <= sy + 1e-8 and abs(yaw) <= angle + 1e-8)
    low, high = np.asarray(DYNAMIC_TCP_BOUNDS)
    margin = DYNAMIC_TCP_TARGET_MARGIN_M
    gaps = np.minimum(goal - low, high - goal) * 1000
    usable = bool(np.all(gaps >= margin * 1000 - 1e-8))
    label = "In training range" if inside else "WARNING outside training range"
    message = (f"{label}. Button Base XYZ ({x:.1f}, {y:.1f}, {point[2]*1000:.1f}) mm, yaw {yaw:+.1f} deg. "
               f"Training X {cx-sx:g}..{cx+sx:g}, Y {cy-sy:g}..{cy+sy:g} mm, yaw +/-{angle:g} deg. "
               f"Goal TCP margins XYZ (mm) {gaps.round(1).tolist()}.")
    if not usable:
        message += f" Goal outside usable TCP workspace (required margin {margin*1000:g} mm)."
    if not inside or not usable:
        message += (f" To center, shift button by Base X {dx:+.1f}, Y {dy:+.1f} mm. "
                    "Check height and goal, align edges with Base axes, then restart policy.")
    return dict(in_training_range=inside, base_xy_mm=[x, y], yaw_deg=yaw, shift_to_center_mm=[dx, dy],
                goal_tcp_margins_mm=gaps.tolist(), goal_in_target_workspace=usable, message=message)


def setup_report(setup, primary, goal):
    report = button_placement(primary, goal, setup.button_layout)
    return dict(placement=report, setup_valid=report["goal_in_target_workspace"])
