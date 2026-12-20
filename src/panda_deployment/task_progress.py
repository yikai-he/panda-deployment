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
