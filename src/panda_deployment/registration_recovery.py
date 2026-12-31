"""Policy-side registration barrier. Only the controller can acknowledge rest."""
import math

import numpy as np

from .control_protocol import CAMERA_MAX_AGE_NS, LAB_STATE_MAX_AGE_NS, RECOVERY_NS
from .lab_tasks import LAB_POLICY_IDS
from .perception.symmetry import BOX_ROTATIONS


def check_continuity(reference, packet):
    if (reference.frame.stream_epoch != packet.frame.stream_epoch
            or reference.frame.frame_id != packet.frame.frame_id or reference.poses.keys() != packet.poses.keys()):
        raise RuntimeError("Perception recovery changed camera stream or targets")
    for key, pose in packet.poses.items():
        before = reference.poses[key].T_frame_object
        after = pose.T_frame_object
        delta = before[:3, :3].T @ after[:3, :3]
        rotations = delta @ BOX_ROTATIONS["cube"] if key == "cube" else delta[None]
        score = np.trace(rotations, axis1=1, axis2=2).max()
        if not (np.linalg.norm(before[:3, 3] - after[:3, 3]) <= .010
                and score >= 1 + 2 * math.cos(math.radians(10))):
            raise RuntimeError(f"Perception recovery pose discontinuity: {key}")


class RegistrationRecovery:
    def __init__(self, acquisition_stamp=None):
        self.acquisition_stamp = acquisition_stamp
        self.epoch = 0
        self.registering = False
        self.seen = 0
        self.reference = self.started = self.ack = None
        self.valid = self.count = self.resumed = self.duration = 0
        self.last = self.generation = self.first_action_ns = None

    def wrap(self, register):
        def call(*args, **kwargs):
            self.registering = True
            self.epoch += 1
            try:
                return register(*args, **kwargs)
            finally:
                self.registering = False
        return call

    def report(self, now):
        elapsed = self.duration + (now - self.started if self.started is not None else 0)
        wall = now - self.first_action_ns if self.first_action_ns is not None else 0
        return dict(execution_wall_s=wall / 1e9, active_execution_s=max(0, wall - elapsed) / 1e9,
                    pause_count=self.count, recovery_count=self.resumed,
                    recovery_failures=self.count - self.resumed, pause_duration_s=elapsed / 1e9)

    def tick(self, clock, packet, history, now):
        epoch = self.epoch
        active = clock.session is not None and clock.session == history.active_session()
        if not active or self.reference is None:
            self.seen = epoch
        else:
            with history.lock:
                latest = history.samples[-1] if history.samples else None
                generation = history.generation
            if latest:
                now = max(now, latest[0])
            state = latest[2] if latest else {}
            if state.get("task_steps") == clock.step_limit and self.started is None:
                return clock.tick(packet, history, now)
            if self.started is not None and self.ack and state and state.get("pause_sequence") is None:
                if state["task_steps"] != self.steps + 1:
                    raise RuntimeError("Unexpected progress after perception pause")
                self.duration += now - self.started
                self.resumed += 1
                self.started = self.ack = None
                if state["task_steps"] == clock.step_limit:
                    return clock.tick(packet, history, now)
                print("Perception resumed at step", state["task_steps"], flush=True)
            if epoch != self.seen:
                self.seen = epoch
                self.valid = 0
                if self.started is None:
                    self.count += 1
                    self.started = now
                    clock.decisions.reset_history()
                    print("FoundationPose registration: requesting controlled pause", flush=True)
            if self.started is not None:
                if (not latest or not 0 <= now - latest[0] <= LAB_STATE_MAX_AGE_NS or state["status"] != "ok"
                        or generation != clock.generation[1] or state["controller_status"] != "moving"
                        or state["task_start_sequence"] != clock.start_sequence):
                    raise RuntimeError("Robot state lost or changed during registration")
                if self.acquisition_stamp:
                    acquired = self.acquisition_stamp()
                    if acquired is None or now - acquired > CAMERA_MAX_AGE_NS:
                        raise RuntimeError("Camera acquisition lost during registration")
                if now - self.started >= RECOVERY_NS:
                    # Never resume after the local deadline. Let the controller report
                    # its own timeout, even if its first pause tick arrived later.
                    if now - self.started > RECOVERY_NS + 1_000_000_000:
                        raise RuntimeError("FoundationPose recovery exceeded 15 s")
                if state.get("pause_sequence") and not self.ack:
                    self.ack = state["pause_sequence"]
                    self.steps = state["task_steps"]
                    self.rest_ns = now
                fresh = packet and packet.frame.acquisition_monotonic_ns
                aligned = False
                if self.ack and not self.registering and fresh and self.rest_ns < fresh <= now:
                    try:
                        row, gen, _ = history.aligned(fresh, now)
                        identity = row.get("robot_state", {})
                        aligned = (gen == generation and identity.get("pause_sequence") == self.ack
                                   and identity.get("task_steps") == self.steps)
                    except ValueError:
                        pass  # keep sending holds until a new aligned sample arrives
                if (aligned
                        and now - fresh <= CAMERA_MAX_AGE_NS and packet.tracked >= 1
                        and (self.last is None or (fresh > self.last and
                            packet.frame.frame_number > self.previous.frame.frame_number))):
                    check_continuity(self.reference, packet)
                    if self.valid and self.generation == packet.generation:
                        check_continuity(self.previous, packet)
                    self.previous = packet
                    self.last = fresh
                    self.valid = self.valid + 1 if self.generation == packet.generation else 1
                    self.generation = packet.generation
                else:
                    self.valid = 0
                if self.valid < 3 or now - self.started >= RECOVERY_NS:
                    return dict(tick_ns=now, scheduler="registration_wait", execution_disabled=False,
                                registration_hold=dict(registration_wait=True, tick_ns=now,
                                    task=LAB_POLICY_IDS[clock.decisions.preview.task],
                                    reader=clock.session[0][0], controller=clock.session[0][1],
                                    start=clock.start_sequence))
        record = clock.tick(packet, history, now)
        if "policy" in record:
            if self.epoch != epoch or self.registering:
                record.pop("policy")
            elif self.started is None:
                if self.first_action_ns is None:
                    self.first_action_ns = now
                self.reference = packet
            elif record["policy"]["robot_state"].get("pause_sequence") != self.ack:
                record.pop("policy")
        return record
