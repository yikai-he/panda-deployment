"""Bounded Home supervisor trace. No device access or file I/O during sampling."""
from collections import deque
import json
import math
import time


class HomeTrace:
    def __init__(self, task, route, capacity=30000):
        # More than 540 seconds at 50 Hz. Retain the latest samples on overflow.
        self.task = task
        self.limit = route.measured_j7_limit_rad_s
        self.j1_j6_limit = route.measured_j1_j6_limit_rad_s
        self.desired_limit = route.wrist_angular_limit_rad_s
        self.wrist_factor = route.wrist_factor
        self.rows = deque(maxlen=capacity)
        self.dropped = 0
        self.phase = "precheck"
        self.preview = None

    def append(self, event, **fields):
        # A diagnostic failure must not interrupt the fault-to-stop path.
        try:
            if len(self.rows) == self.rows.maxlen:
                self.dropped += 1
            self.rows.append(dict(event=event, phase=self.phase, host_monotonic_ns=time.monotonic_ns(), **fields))
        except Exception:
            self.dropped += 1

    def observe(self, raw):
        try:
            joints = {}
            for name in ("q", "q_d", "dq", "dq_d"):
                values = tuple(map(float, getattr(raw, name)))
                if len(values) != 7 or not all(map(math.isfinite, values)):
                    raise ValueError(name)
                joints[name] = values
            self.append("sample", robot_time_ms=int(raw.time.to_msec()),
                        robot_mode=raw.robot_mode.name, **joints)
        except Exception as exc:
            # Leave validation and stopping to the existing supervisor.
            self.append("sample_unavailable", error=type(exc).__name__)

    def event(self, name, **details):
        if name == "wrist_preview":
            self.preview = details
        self.append(name, **details)

    def save(self, directory, error=None):
        if self.preview is None:
            return None
        directory.mkdir(parents=True, exist_ok=True)
        path = directory / f"wrist_{self.task}_{time.time_ns()}.jsonl"
        moving = [r for r in self.rows if r["event"] == "sample" and r["phase"] == "motion"]
        summary = dict(task=self.task, path=str(path), dropped=self.dropped,
                       unavailable=sum(r["event"] == "sample_unavailable" for r in self.rows),
                       wrist_factor=self.wrist_factor, measured_j1_j6_limit_rad_s=self.j1_j6_limit,
                       motion_samples=len(moving), limit_rad_s=self.limit, desired_limit_rad_s=self.desired_limit,
                       stop_confirmed=any(r["event"] == "stop_confirmed" for r in self.rows),
                       completed=any(r["event"] == "completed" for r in self.rows),
                       error=str(error) if error is not None else None)
        trip = next((r for r in moving if abs(r["dq"][6]) > self.limit
                     or abs(r["dq_d"][6]) > self.desired_limit), None)
        summary["first_j7_exceedance"] = None if trip is None else dict(
            robot_time_ms=trip["robot_time_ms"], measured_rad_s=trip["dq"][6], desired_rad_s=trip["dq_d"][6])
        summary["max_motion_interval_ms"] = max(
            (b["robot_time_ms"] - a["robot_time_ms"] for a, b in zip(moving, moving[1:])), default=None)
        for key in ("dq", "dq_d"):
            summary["peak_abs_" + key + "7_rad_s"] = max((abs(r[key][6]) for r in moving), default=None)
        with path.open("x", encoding="utf-8") as stream:
            for row in self.rows:
                stream.write(json.dumps(row, allow_nan=False) + "\n")
            stream.write(json.dumps(dict(event="summary", **summary), allow_nan=False) + "\n")
        return summary
