"""Policy scheduling in host monotonic nanoseconds. The caller owns all clocks and I/O."""
from dataclasses import dataclass


@dataclass
class TaskProgress:
    period_ns: int
    final_delay_ns: int
    remaining: int = 0
    next_ns: int = 0
    last_message_ns: int = 0
    last_arm_ns: int = 0

    def authorize(self, steps):
        self.remaining = steps
        self.next_ns = self.last_message_ns = self.last_arm_ns = 0

    def accept(self, submitted_ns, arm_submitted):
        """Every accepted action advances the task, even without an arm update."""
        interval = submitted_ns - self.last_message_ns if self.last_message_ns else None
        arm_interval = None
        if arm_submitted:
            if self.last_arm_ns:
                arm_interval = submitted_ns - self.last_arm_ns
            self.last_arm_ns = submitted_ns
        self.last_message_ns = submitted_ns
        self.remaining -= 1
        self.next_ns = submitted_ns + (self.period_ns if self.remaining else self.final_delay_ns)
        return interval, arm_interval

    def completion_due(self, now_ns):
        return not self.remaining and now_ns >= self.next_ns

    def window_wait_ns(self, now_ns, poll_ns):
        """Keep the last two sleeps within half a poll and one poll when possible."""
        remaining = self.next_ns - now_ns
        if remaining <= 0:
            return poll_ns
        half = poll_ns // 2
        if poll_ns < remaining < poll_ns + half:
            return remaining - half
        return max(half, min(poll_ns, remaining))


def episode_outcome(status, reason):
    """Classify controller termination only. Physical task success needs separate evidence."""
    if status == "stopped" and reason == "task_success":
        return "success"
    if status == "stopped" and reason == "task_step_limit":
        return "horizon"
    if status == "stopped" and reason == "stop_requested":
        return "manual_stop"
    if reason in ("task_action_rejected", "command_rejected"):
        return "action_rejected"
    if reason == "motion_completion_timeout":
        return "motion_timeout"
    if reason == "perception_recovery_timeout":
        return "perception_timeout"
    if reason == "xyz_action_sender_disconnected":
        return "sender_lost"
    if reason in ("controlled_stop_failed", "controlled_stop_not_stationary",
                  "controlled_stop_state_failed", "robotiq_stop_unconfirmed"):
        return "stop_unconfirmed"
    return "fault"
