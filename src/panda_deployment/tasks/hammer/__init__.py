"""Hammer measures the nail disk along the calibrated drive axis."""

import math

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


def finite(value):
    return type(value) in (float, int) and math.isfinite(value)


class DescentScreen:
    """Advisory Hammer descent screening for live telemetry and offline replay."""

    def __init__(self, force_n=8, gap_mm=5, speed_mm_s=5):
        self.force_n = force_n
        self.gap_mm = gap_mm
        self.speed_mm_s = speed_mm_s
        self.stopped = False
        self.history = []
        self.since = None

    def reset_window(self):
        self.history.clear()
        self.since = None

    def observe(self, row):
        if (self.stopped or row.get("current_errors") or row.get("robot_mode") == "Reflex"
                or any(row.get("cartesian_collision") or ()) or any(row.get("joint_collision") or ())):
            self.stopped = True
            return None
        ms = row.get("robot_ms")
        gap = row.get("tcp_z_error_mm")
        ee = row.get("ee_base_m")
        wrench = row.get("O_F_ext_hat_K")
        if (row.get("robot_mode") != "Move" or row.get("command_sequence") is None
                or not finite(ms) or not finite(gap) or gap < self.gap_mm
                or ee is None or len(ee) != 3 or not finite(ee[2])
                or wrench is None or len(wrench) != 6 or not finite(wrench[2])):
            self.reset_window()
            return None
        if self.history and not 0 < ms - self.history[-1][0] <= 50:
            self.reset_window()
        # EE motion excludes changes to the TCP offset during finger closure.
        self.history.append((ms, ee[2]))
        while len(self.history) > 1 and ms - self.history[1][0] >= 40:
            self.history.pop(0)
        dt = ms - self.history[0][0]
        if dt < 40:
            return None
        vz = (ee[2] - self.history[0][1]) * 1e6 / dt
        if abs(vz) > self.speed_mm_s or (self.force_n is not None and wrench[2] > -self.force_n):
            self.since = None
        elif self.since is None:
            self.since = ms
        elif ms - self.since >= 20:
            return vz
        return None


def summarize_descent(first, rows):
    """Report observed time differences only, never predict stopping distance."""
    reflex = next((r for r in rows if "cartesian_reflex" in (r["current_errors"] or ())), None)
    result = dict(advisory_only=True, first_warning=first, reflex_observed=reflex is not None,
                  device_lead_ms=None, host_lead_ms=None)
    if first and reflex and reflex["monotonic_ns"] > first["monotonic_ns"]:
        result["host_lead_ms"] = (reflex["monotonic_ns"] - first["monotonic_ns"]) / 1e6
        if finite(reflex["robot_ms"]) and reflex["robot_ms"] > first["robot_ms"]:
            result["device_lead_ms"] = reflex["robot_ms"] - first["robot_ms"]
    return result
