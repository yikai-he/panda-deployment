"""Offline-only decisions. No device, controller, ROS or SDK calls."""
from panda_deployment.task_progress import TaskProgress

PERIOD_NS = 125_000_000


def schedule(steps):
    if not 1 <= steps <= 200:
        raise ValueError("invalid replay horizon")
    progress = TaskProgress(PERIOD_NS, PERIOD_NS)
    progress.authorize(steps)
    return progress


def decision(progress, now_ns, *, fault, manual_stop):
    """Run after supervision. The caller exits on the first terminal event."""
    if fault:
        return "fault"
    if manual_stop:
        return "manual_stop"
    if progress.remaining:
        return "submit" if now_ns >= progress.next_ns else "wait"
    return "window_end" if progress.completion_due(now_ns) else "wait"


def outcome(trigger, summary, *, inside=None, blocked=None):
    """Separate the policy endpoint from the later confirmed arm stop."""
    if trigger not in ("manual_stop", "fault", "window_end"):
        raise ValueError("missing terminal event")
    if trigger == "fault" or summary["primary_failure_code"] or summary["final_controller_state"] == "fault":
        return "fault", None
    if not (summary["stop_requested"] and summary["stop_confirmed"] is True
            and summary["final_controller_state"] == "stopped"):
        return "stop_unconfirmed", None
    if trigger == "manual_stop":
        return "manual_stop", None
    if not summary["reach_lifecycle"]["steps_exhausted"]:
        raise ValueError("incomplete replay")
    success = False if inside is False or blocked is True else (
        True if inside is True and blocked is False else None)
    return "horizon", success


def wait_ns(remaining_ns, poll_ns):
    """Leave a half-poll for the final wakeup if a full poll would leave less."""
    half = poll_ns // 2
    if poll_ns < remaining_ns < poll_ns + half:
        return remaining_ns - half
    return max(half, min(poll_ns, remaining_ns))
