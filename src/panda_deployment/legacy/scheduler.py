"""Latest-only scheduling for recorded dry runs."""
from dataclasses import dataclass

from ..control_protocol import PERIOD_NS, positive_int


@dataclass(frozen=True)
class TimedAction:
    source: tuple[str, int]
    sequence: int
    timestamp_ns: int
    record: dict

    def __post_init__(self):
        positive_int(self.timestamp_ns, "action timestamp_ns")
        frame_id, epoch = self.source
        if (not isinstance(frame_id, str) or not frame_id or type(epoch) is not int or epoch < 0
                or type(self.sequence) is not int or self.sequence < 0):
            raise ValueError("action requires a camera frame, stream epoch and frame sequence")


@dataclass(frozen=True)
class ControlTick:
    timestamp_ns: int
    missed_cycles: int
    sample: TimedAction | None
    rejection: str | None


class ControlScheduler:
    """A fixed task-rate grid and one pending action, driven by a monotonic clock."""

    def __init__(self, start_ns: int, *, period_ns: int = PERIOD_NS, max_action_age_ns: int | None = None):
        self.next_tick_ns = positive_int(start_ns, "start_ns")
        self.period_ns = positive_int(period_ns, "period_ns")
        self.max_action_age_ns = (self.period_ns if max_action_age_ns is None
                                  else positive_int(max_action_age_ns, "max_action_age_ns"))
        self.pending: TimedAction | None = None
        self._last_source_ns = 0
        self._sequences: dict[tuple[str, int], int] = {}
        self._last_delivered_ns: int | None = None

    def offer(self, sample: TimedAction) -> tuple[TimedAction | None, str | None]:
        if sample.sequence <= self._sequences.get(sample.source, -1):
            return sample, "duplicate_or_out_of_order_action"
        if sample.timestamp_ns < self._last_source_ns:
            return sample, "out_of_order_action_timestamp"
        self._last_source_ns = sample.timestamp_ns
        self._sequences[sample.source] = sample.sequence
        previous, self.pending = self.pending, sample
        return previous, "superseded_action" if previous is not None else None

    def discard_pending(self) -> TimedAction | None:
        sample, self.pending = self.pending, None
        return sample

    def tick(self, now_ns: int) -> ControlTick | None:
        positive_int(now_ns, "tick timestamp_ns")
        if now_ns < self.next_tick_ns:
            return None
        skipped = (now_ns - self.next_tick_ns) // self.period_ns
        self.next_tick_ns += (skipped + 1) * self.period_ns
        sample = self.pending
        if sample is None or sample.timestamp_ns > now_ns:
            return ControlTick(now_ns, skipped + 1, None, "no_new_action")
        self.discard_pending()
        if now_ns - sample.timestamp_ns > self.max_action_age_ns:
            return ControlTick(now_ns, skipped + 1, sample, "expired_action")
        if self._last_delivered_ns is not None and now_ns - self._last_delivered_ns < self.period_ns:
            return ControlTick(now_ns, skipped + 1, sample, "control_tick_too_close")
        self._last_delivered_ns = now_ns
        return ControlTick(now_ns, skipped, sample, None)
