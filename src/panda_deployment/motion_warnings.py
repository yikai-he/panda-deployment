"""Advisory telemetry only. No robot references, control decisions or disk I/O."""
from collections import deque
import logging
import math
from queue import Empty, Full, Queue
from threading import Thread

NEAR_FRACTION = 0.8
RESOLUTION_M = 0.0005
GOAL_RADIUS_M = 0.05
GAP_CODES = {"acceptance_gap_s", "observation_gap_s"}
INFO_CODES = GAP_CODES | {"target_over_limit_m", "target_stalled_m"}
SUMMARY_ONLY = {"measured_ee_speed_m_s", "tracking_near_limit_m", "target_near_limit_m",
                "tracking_growing_m", "moving_near_goal_m", "goal_reversals"}


class EventLog:
    """One bounded, best-effort log channel for the controller or Home process."""
    def __init__(self, logger):
        self.queue = Queue(maxsize=32)

        def consume():
            while True:
                event = self.queue.get()
                if event is None:
                    return
                try:
                    level = {"INFO": logging.INFO, "WARNING": logging.WARNING, "ERROR": logging.ERROR,
                             "FAULT": logging.ERROR}[event["severity"]]
                    if "event" in event and "session" in event:
                        details = " ".join(f"{key}={value}" for key, value in event.items()
                                           if key not in ("event", "session", "episode_start_ns", "severity",
                                                          "warning_code", "now_ns"))
                        logger.log(level, "Panda %s %s %s", event.get("warning_code", ""),
                                   event["event"], details)
                    else:
                        logger.log(level, "Panda %s", event)
                except Exception:
                    pass

        self.worker = Thread(target=consume, name="reach-diagnostics", daemon=True)
        self.worker.start()

    def send(self, event):
        try:
            self.queue.put_nowait(event)
            return True
        except Full:
            return False

    def close(self):
        # Only called after controller.stop(). Never block teardown on a log handler.
        if not self.send(None):
            try:
                self.queue.get_nowait()
            except Empty:
                pass
            self.send(None)
        self.worker.join(timeout=0.25)


class ReachWarnings:
    def __init__(self, emit, radius=GOAL_RADIUS_M, *, home=False):
        self.home = home
        self.radius = radius
        self.emit = emit
        self.stats = {}
        self.trends = dict(tracking="unknown", target="unknown", goal="unknown")
        self.tracking = deque(maxlen=5)
        self.targets = deque(maxlen=12)
        self.positions = deque(maxlen=7)
        self.target = self.last_anchor = self.last_goal_distance = None
        self.next_sample = 0

    def check(self, code, now, active, value, **context):
        s = self.stats.get(code)
        if not active:
            if s and not s["recovered"]:
                s.update(recovered=True, recovered_ns=now)
                if self.home or code not in SUMMARY_ONLY:
                    self.emit("INFO", "recovered", warning_code=code, now_ns=now)
            return
        if s is None:
            s = self.stats[code] = dict(first_seen_ns=now, last_seen_ns=now, occurrence_count=0,
                                        maximum_value=value, duration_s=0., recovered=True)
        s.update(context)
        new = s["recovered"]
        if not new:
            s["duration_s"] += (now - s["last_seen_ns"]) / 1e9
        s.update(last_seen_ns=now, maximum_value=max(value, s["maximum_value"]),
                 occurrence_count=s["occurrence_count"] + 1, recovered=False, recovered_ns=None)
        if not self.home and code in SUMMARY_ONLY:
            return
        if code in GAP_CODES:
            s["consecutive"] = 1 if new else s["consecutive"] + 1
        if new:
            level = "INFO" if code in INFO_CODES else "WARNING"
            event = "onset"
        elif code in GAP_CODES and s["consecutive"] == 3:
            level, event = "WARNING", "persistent"
        elif self.home and now - s["last_log_ns"] >= 5_000_000_000:
            level, event = "WARNING", "persistent"
        else:
            return
        s["last_log_ns"] = now
        self.emit(level, event, warning_code=code, now_ns=now, value=value, **context)

    def speed(self, sample, threshold):
        velocity = sample.estimated_cartesian_velocity_base
        if threshold is not None and velocity is not None:
            value = math.hypot(*velocity.linear_m_s)
            self.check("measured_ee_speed_m_s", sample.host_observed_monotonic_ns, value > threshold, value)

    def motion(self, now, tracking, remaining, target, limits):
        self.check("tracking_near_limit_m", now, tracking >= NEAR_FRACTION * limits.tracking_error_limit_m, tracking)
        self.check("target_near_limit_m", now, remaining >= NEAR_FRACTION * limits.target_error_limit_m, remaining)
        if self.target != target:
            self.target = target
            self.targets.clear()
            self.trends["target"] = "unknown"
            self.check("target_stalled_m", now, False, remaining)
        if now < self.next_sample:
            return
        self.next_sample = now + 50_000_000
        x = self.tracking
        x.append(tracking)
        if len(x) == x.maxlen:
            growing = x[-1] - x[0] > RESOLUTION_M and all(a < b for a, b in zip(x, list(x)[1:]))
            self.trends["tracking"] = ("growing" if growing else
                                       "stable" if max(x) - min(x) <= RESOLUTION_M else "variable")
            self.check("tracking_growing_m", now, growing, tracking)
        y = self.targets
        y.append((now, remaining))
        if len(y) >= 2:
            stalled = (now - y[0][0] >= 500_000_000 and remaining > RESOLUTION_M
                       and max(v for _, v in y) - min(v for _, v in y) <= RESOLUTION_M)
            self.trends["target"] = ("stalled" if stalled else "decreasing"
                                     if y[0][1] - remaining > RESOLUTION_M else "unknown")
            self.check("target_stalled_m", now, stalled, remaining)

    def action(self, now, previous, anchor, period, request):
        if previous is not None:
            self.check("acceptance_gap_s", now, now - previous > 1.5 * period, (now - previous) / 1e9)
        if anchor is not None and self.last_anchor is not None:
            gap = anchor - self.last_anchor
            self.check("observation_gap_s", now, gap > 1.5 * period, gap / 1e9)
        self.last_anchor = anchor
        if request is None or request.goal is None:
            return
        tcp = request.execution_tcp
        distance = math.dist(tcp, request.goal)
        near = distance <= self.radius
        approaching = self.last_goal_distance is not None and self.last_goal_distance - distance > RESOLUTION_M
        self.last_goal_distance = distance
        if not near:
            self.positions.clear()
        else:
            self.positions.append(tcp)
        deltas = [tuple(b - a for a, b in zip(p, q)) for p, q in zip(self.positions, list(self.positions)[1:])]
        moving = len(deltas) >= 4 and all(math.hypot(*v) > RESOLUTION_M for v in deltas)
        reversals = sum(sum(a*b for a, b in zip(p, q)) < 0 for p, q in zip(deltas, deltas[1:]))
        oscillating = moving and reversals >= 2
        self.trends["goal"] = ("oscillating" if oscillating else "moving_near_goal" if moving
                               else "near" if near else "approaching" if approaching else "outside")
        self.check("moving_near_goal_m", now, moving, sum(math.hypot(*v) for v in deltas))
        self.check("goal_reversals", now, oscillating, reversals)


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
