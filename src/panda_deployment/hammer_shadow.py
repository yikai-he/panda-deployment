"""Advisory Hammer descent screening shared by live telemetry and offline replay."""
import math


def finite(value):
    return type(value) in (float, int) and math.isfinite(value)


class DescentScreen:
    """One episode, device clock only. No Robot or command interfaces."""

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


def summarize(first, rows):
    """Report observed time differences only, never predict stopping distance."""
    reflex = next((r for r in rows if "cartesian_reflex" in (r["current_errors"] or ())), None)
    result = dict(advisory_only=True, first_warning=first, reflex_observed=reflex is not None,
                  device_lead_ms=None, host_lead_ms=None)
    if first and reflex and reflex["monotonic_ns"] > first["monotonic_ns"]:
        result["host_lead_ms"] = (reflex["monotonic_ns"] - first["monotonic_ns"]) / 1e6
        if finite(reflex["robot_ms"]) and reflex["robot_ms"] > first["robot_ms"]:
            result["device_lead_ms"] = reflex["robot_ms"] - first["robot_ms"]
    return result
