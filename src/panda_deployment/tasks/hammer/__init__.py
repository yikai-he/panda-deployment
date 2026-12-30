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


def nail_goal(episode, center_world):
    return center_world + episode.spec["nail_target_m"] * episode.axis


def configure_goal(episode, data, world_camera, nail):
    if nail is None:
        if episode.mode == "auto":
            raise ValueError("Automatic Hammer goal requires the calibrated nail axis")
    elif nail.zero is None:
        episode.axis = -episode.world_base[:3, 0].copy()
    else:
        zero = world_camera @ nail.zero
        episode.axis = -zero[:3, 0]
        if episode.mode == "auto":
            episode.goal = nail_goal(episode, zero[:3, 3])


def auto_goal(episode, point):
    # The hammer body cannot supply the unloaded nail center.
    raise ValueError("Hammer needs a frozen unloaded disk before inference")


def validate_offsets(data):
    if data.get("nail_rotation_base") is not None or "nail_disk" in (data.get("T_cad_task_object") or {}):
        raise ValueError("Nail pose already uses the calibrated disk frame. Remove nail overrides.")


def setup_report(setup, primary, goal):
    from ...lab_tasks import xy_placement

    return dict(placement=xy_placement(setup.episode.task, primary["position_base_m"]))
