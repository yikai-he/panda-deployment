"""Latest-pose Lab policy clock. All times use the local monotonic clock."""
from copy import copy
from collections import Counter, defaultdict, deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import json
import os
from threading import Condition, Event
import time

import numpy as np

from .control_protocol import CAMERA_MAX_AGE_NS, LAB_STATE_MAX_AGE_NS
from .experiment_log import write_frame
from .lab_tasks import CONTROL, HOME_TASKS, LAB_POLICY_IDS, TASKS, CLOSED_OFFSET, DYNAMIC_TASKS
from .perception.interfaces import TrackingStatus
from .perception.task_observation import vector3

PERIOD = 1_000_000_000 // CONTROL["control_freq"]
ALIGN_WAIT_NS = 25_000_000


class StateHistory:
    """Bounded history of measured pad centers, never interpolate across sessions."""
    def __init__(self, pads):
        self.pads = pads
        self.samples = deque(maxlen=256)
        self.session = None
        self.generation = 0
        self.error = "waiting for robot state"
        self.authorization = 0
        self.status = None
        self.progress = None
        self.lock = Condition()

    def add(self, row, reset=None):
        with self.lock:
            session = row["reader_session_id"], row.get("controller_session_id")
            stamp = row["robot_state_receive_monotonic_ns"]
            if reset or self.session != session or (self.samples and stamp is not None
                                                   and stamp < self.samples[-1][0]):
                self.samples.clear()
                self.generation += 1
            status = row.get("controller_status")
            if status == "armed" and (self.status != status or self.session != session):
                self.authorization += 1
            self.progress = (row.get("task_start_sequence"), row.get("task_steps"))
            self.status = status
            self.session = session
            try:
                if row["failure_code"] or stamp is None:
                    raise ValueError(row["failure_code"] or "missing robot timestamp")
                if not self.pads and row["gripper_opening_ratio"] != 0:
                    raise ValueError("gripper not closed")
                tcp = self.pads.tcp(row) if self.pads else vector3(row["tcp_position_base_m"])
                width = row["gripper_width_m"]
                if not 0 <= width <= .085:
                    raise ValueError("invalid gripper width")
            except ValueError as exc:
                if self.samples:
                    self.generation += 1
                self.samples.clear()
                self.error = str(exc)
                self.lock.notify_all()
                return
            if not self.samples or stamp > self.samples[-1][0]:
                identity = {k: row.get(k) for k in ("reader_session_id", "controller_session_id",
                                                    "controller_sequence", "controller_status", "status",
                                                    "task_start_sequence", "task_steps", "pause_sequence")}
                self.samples.append((stamp, np.r_[tcp, width], identity))
            self.error = None
            self.lock.notify_all()

    def wait_for_bracket(self, stamp, now, *, task, waiting_for_arm=False):
        """Wait only for a missing right endpoint. aligned() validates both."""
        if stamp is None or not 0 <= now - stamp < CAMERA_MAX_AGE_NS:
            return False
        with self.lock:
            # Dynamic tools also need width interpolation during motion.
            if task not in DYNAMIC_TASKS and not (
                    task in HOME_TASKS and waiting_for_arm and self.status == "disarmed"):
                return False
            if (self.error or not self.samples or self.samples[-1][0] >= stamp
                    or stamp - self.samples[-1][0] > PERIOD):
                return False
            generation = self.generation
            timeout = min(ALIGN_WAIT_NS, CAMERA_MAX_AGE_NS - (now - stamp))
            self.lock.wait_for(lambda: self.generation != generation or self.error
                               or (self.samples and self.samples[-1][0] >= stamp),
                               timeout=timeout / 1e9)
            return True

    def active_session(self):
        with self.lock:
            if self.status in ("armed", "moving"):
                return self.session, self.authorization
            return None

    def completed(self, session, start, step_limit=CONTROL["horizon"]):
        with self.lock:
            return (self.status == "disarmed" and (self.session, self.authorization) == session
                    and self.progress == (start, step_limit))

    def aligned(self, stamp, now):
        with self.lock:
            if self.error:
                raise ValueError(self.error)
            after = None
            for t, value, identity in reversed(self.samples):
                if t > stamp:
                    after = t, value, identity
                    continue
                if t == stamp:
                    after = t, value, identity
                if after is None:
                    break
                end, other, anchor = after
                if not t <= stamp <= end <= now or now - t > LAB_STATE_MAX_AGE_NS or end - t > PERIOD:
                    raise ValueError("stale or sparse robot samples")
                weight = (stamp - t) / (end - t) if end > t else 0
                state = value + weight * (other - value)
                row = dict(tcp_base_m=state[:3], width_m=float(state[3]))
                if (all(r["status"] == "ok" and type(r["controller_sequence"]) is int for r in (identity, anchor))
                        and identity["controller_sequence"] <= anchor["controller_sequence"]
                        and identity["pause_sequence"] == anchor["pause_sequence"]):
                    start = anchor["task_start_sequence"]
                    if identity["controller_status"] == anchor["controller_status"]:
                        row["robot_state"] = dict(anchor, task_steps=identity["task_steps"])
                    elif (identity["controller_status"] == "disarmed" and anchor["controller_status"] == "armed"
                          and anchor["pause_sequence"] is None and anchor["task_steps"] == 0
                          and type(start) is int and identity["controller_sequence"] <= start < anchor["controller_sequence"]
                          and self.status == "armed" and self.authorization == 1 and self.progress == (start, 0)):
                        # This bracket identifies an authorization boundary, never an action sample.
                        row["arm_transition"] = start
                return row, self.generation, [t, end]
            raise ValueError("camera timestamp outside robot history")


@dataclass(frozen=True)
class Packet:
    frame: object
    poses: dict
    generation: int
    tracked: int
    processing_ms: float


class Latest:
    """Keep discontinuities even when a failed pose is overwritten between ticks."""
    def __init__(self, targets):
        self.targets = set(targets)
        self.lock = Condition()
        self.packet = None
        self.count = self.tracked = self.generation = 0

    def publish(self, frame, poses, elapsed_ms):
        with self.lock:
            self.count += 1
            last = self.packet.frame if self.packet else None
            if last is not None and (frame.stream_epoch != last.stream_epoch
                                     or frame.frame_id != last.frame_id):
                self.generation += 1
                self.tracked = 0
            valid = (set(poses) == self.targets and all(
                p.valid and p.status == TrackingStatus.TRACKED and p.frame_id == frame.frame_id
                and p.timestamp_ns == frame.timestamp_ns and p.source_frame_number == frame.frame_number
                and p.object_id == key for key, p in poses.items()))
            if valid:
                self.tracked += 1
            else:
                self.tracked = 0
                self.generation += 1
            self.packet = Packet(frame, poses, self.generation, self.tracked, elapsed_ms)
            self.lock.notify_all()

    def wait_tick(self, previous, due, stop, *, waiting_for_arm):
        timeout = max(0, due - time.monotonic_ns()) / 1e9
        if not waiting_for_arm:
            stop.wait(timeout)
            return due
        # While disarmed refresh READY on perception arrivals. Keep the deadline
        # for stalls and anchor the first action's next tick to its actual start.
        with self.lock:
            self.lock.wait_for(lambda: self.packet is not previous, timeout=timeout)
        return time.monotonic_ns()

    def read(self):
        with self.lock:
            return self.packet


def pose_record(frame, poses):
    return dict(frame_number=frame.frame_number, timestamp_ns=frame.timestamp_ns,
                camera=frame.frame_id, stream_epoch=frame.stream_epoch,
                acquisition_monotonic_ns=frame.acquisition_monotonic_ns,
                poses={k: dict(status=p.status.value, valid=p.valid, error=p.failure_reason,
                               T_camera_cad=p.T_frame_object.tolist() if p.valid else None)
                       for k, p in poses.items()})


class DecisionClock:
    def __init__(self, decisions, *, task_stream=False, setup=None):
        self.setup = setup
        self.task_stream = task_stream
        self.session = None
        self.moving = False
        self.start_sequence = self.final_deadline = None
        if task_stream:
            policy = decisions.preview
            if (not policy or policy.task not in TASKS or policy.source not in ("bc", "native_sac")
                    or decisions.reader is None
                    or (policy.task in ("reach", "button") and decisions.reader.tcp_offset_ee_m != CLOSED_OFFSET)
                    or (policy.task == "hammer" and decisions.episode.axis is None)
                    or (policy.task in DYNAMIC_TASKS and (
                        decisions.pads is None or decisions.reader.tcp_offset_ee_m is not None))
                    or (policy.task not in DYNAMIC_TASKS and (
                        decisions.pads is not None or decisions.reader.tcp_offset_ee_m is None))):
                raise ValueError("Task stream requires a calibrated live object policy")
        self.decisions = decisions
        self.last = self.generation = self.last_stamp = None
        self.accepted = 0
        self.resume_after = None
        fixed = os.getenv("PANDA_FIXED_HORIZON", "0") if task_stream else "1"
        if fixed not in ("0", "1"):
            raise ValueError("PANDA_FIXED_HORIZON must be 0 or 1")
        shorten = task_stream and fixed == "0" and policy.task in HOME_TASKS
        self.post_success_steps = 10 if shorten else None
        self.confirmed_step = None
        self.step_limit = CONTROL["horizon"]

    def tick(self, packet, history, now):
        self.tcp_base = None
        setup = self.setup if self.session is None else None
        if setup:
            setup.guard(history, packet, now)
        record = dict(tick_ns=now, execution_disabled=not self.task_stream)
        final = self.session is not None and history.completed(self.session, self.start_sequence, self.step_limit)
        if final and self.final_deadline is None:
            self.final_deadline = now + 2_000_000_000
        expired = final and now >= self.final_deadline
        if expired or (self.session and not final and history.active_session() != self.session):
            reason = "missing_final_observation" if expired else "authorization_ended"
            self.decisions.episode.terminal = reason
            record.update(scheduler=reason, episode=dict(status=reason, task_success=None))
            return record

        def skip(status, error):
            self.decisions.reset_history()
            if setup and status in ("lost", "stale", "unaligned", "recovering", "initializing"):
                setup.samples.clear()
            record.update(scheduler=status, observation_error=error)
            return record

        if packet is None:
            return skip("initializing", "waiting for first pose")
        f = packet.frame
        stamp = f.acquisition_monotonic_ns
        record.update(pose_record(f, packet.poses), processing_ms=packet.processing_ms)
        if stamp is not None:
            record["age_ms"] = (now - stamp) / 1e6
        if stamp is None or not 0 <= now - stamp <= CAMERA_MAX_AGE_NS:
            self.resume_after = (packet.generation, packet.tracked)
            return skip("stale", "missing or stale camera acquisition")
        if not packet.poses or any(not p.valid for p in packet.poses.values()):
            return skip("lost", "invalid pose")
        baseline = (self.resume_after[1] if self.resume_after and self.resume_after[0] == packet.generation
                    else 0)
        if packet.tracked - baseline < 2:
            return skip("recovering" if self.accepted else "initializing", "waiting for two tracked frames")
        identity = f.stream_epoch, f.frame_number
        if identity == self.last or (self.last_stamp is not None and stamp <= self.last_stamp):
            return skip("no_new_frame", "no new observation for this tick")
        try:
            row, state_generation, bracket = history.aligned(stamp, now)
        except ValueError as exc:
            return skip("unaligned", str(exc))
        if (setup and self.task_stream and setup.phase == "ready" and "arm_transition" in row
                and setup.generation == (packet.generation, state_generation)
                and setup.ready_stream == (f.frame_id, f.stream_epoch)):
            record.update(scheduler="arm_transition", task_start_sequence=row["arm_transition"],
                          robot_bracket_ns=bracket)
            return record
        self.tcp_base = row["tcp_base_m"]
        state = row.get("robot_state") or {}
        if setup and not state:
            return skip("unaligned", "missing controller state at setup")
        if setup and (not setup.sample(packet, row, (packet.generation, state_generation), history, now)
                      or not self.task_stream):
            record.update(scheduler="setup_" + setup.phase, setup_samples=len(setup.samples))
            return record
        if self.task_stream:
            status = state.get("controller_status")
            steps = state.get("task_steps")
            if final:
                if (status != "disarmed" or steps != self.step_limit
                        or state.get("task_start_sequence") != self.start_sequence):
                    return skip("settling", "waiting for post-stop observation")
            else:
                if status not in ("armed", "moving") or steps is None:
                    return skip("waiting_for_arm", "waiting for authorized controller step feedback")
                session = history.active_session()
                if not session or session[0] != (state["reader_session_id"], state["controller_session_id"]):
                    return skip("waiting_for_arm", "controller session changed")
                if self.session is None:
                    if status != "armed":
                        return skip("waiting_for_arm", "cannot join an active motion")
                    self.session = session
                    self.start_sequence = state["task_start_sequence"]
                if (self.session != session or self.start_sequence != state["task_start_sequence"]
                        or (self.moving and status == "armed")):
                    raise RuntimeError("New controller authorization requires a fresh episode")
                self.moving = status == "moving"
                if steps >= self.step_limit:
                    return skip("settling", "waiting for confirmed controller stop")
            row["executed_steps"] = steps
        generation = packet.generation, state_generation
        if generation != self.generation:
            self.decisions.reset_history()
        self.generation = generation
        self.last, self.last_stamp = identity, stamp
        record["robot_bracket_ns"] = bracket
        start = time.monotonic_ns()
        if self.task_stream:
            previous_metrics = copy(self.decisions.episode.metrics)
        result = self.decisions.observe(f, packet.poses, row)
        record["decision_ms"] = (time.monotonic_ns() - start) / 1e6
        record.update(result)
        if "observation_error" in result:
            return skip("invalid", result["observation_error"])
        self.resume_after = None
        self.accepted += 1
        record["scheduler"] = "tracking"
        preview = result.get("preview", {})
        if self.task_stream:
            ready = time.monotonic_ns()
            authorized = (history.completed(self.session, self.start_sequence, self.step_limit) if final
                          else history.active_session() == self.session)
            if (history.generation != state_generation or not authorized
                    or not 0 <= ready - bracket[0] <= LAB_STATE_MAX_AGE_NS):
                record.pop("action", None)
                self.decisions.episode.metrics = previous_metrics
                record["episode"].update(previous_metrics.report())
                if self.decisions.episode.terminal:
                    self.decisions.episode.terminal = "invalid_terminal_observation"
                    record["episode"].update(status="invalid_terminal_observation", task_success=None)
                return skip("stale", "state expired during inference")
            if not self.decisions.episode.terminal and "action" in result:
                if (self.post_success_steps is not None and self.confirmed_step is None
                        and steps > 0 and record["episode"].get("success_confirmed")):
                    self.confirmed_step = steps
                    self.step_limit = min(CONTROL["horizon"], steps + self.post_success_steps)
                    self.decisions.episode.metrics.step_limit = self.step_limit
                    print(f"Success confirmed at step {steps}. Stop by step {self.step_limit}.", flush=True)
                policy = self.decisions.preview
                record["policy"] = dict(
                    execution_mode="inference_only", task=LAB_POLICY_IDS[policy.task],
                    source=policy.source, task_id=policy.task_id, robot_state=state,
                    tcp_offset_ee_m=self.decisions.reader.tcp_offset_ee_m,
                    pad_calibration_id=self.decisions.pads.calibration_id if policy.task in DYNAMIC_TASKS else None,
                    observation_valid=True, action_valid=True,
                    action=record.pop("action"),
                    action_ready_monotonic_ns=ready, sample_ns=bracket[0])
                if self.step_limit < CONTROL["horizon"]:
                    record["policy"]["stop_step"] = self.step_limit
            record["episode"]["step_limit"] = self.step_limit
        elif (state.get("controller_status") == "disarmed" and preview.get("source") in ("native_sac", "bc")
                and preview.get("execution_disabled") is True
                and history.generation == state_generation and time.monotonic_ns() - bracket[0] <= LAB_STATE_MAX_AGE_NS):
            # The later bracket sample identifies a real controller sequence, never a synthetic one.
            record["controller_preview"] = dict(task=LAB_POLICY_IDS[preview["task"]],
                                                action=preview["masked_action"], robot_state=row["robot_state"],
                                                execution_disabled=True, sample_ns=bracket[0])
        return record


def percentiles(metrics):
    return {name: dict(samples=len(v), **dict(zip(("p50", "p95", "p99"),
                    np.percentile(v, [50, 95, 99]).tolist()))) for name, v in metrics.items() if v}


def run_live(source, build_pipeline, decisions, output, limit=None, *, task_stream=False, setup_only=False, visualize=False):
    """GPU resources belong to the perception thread. No ROS command publisher."""
    from .registration_recovery import RegistrationRecovery
    recovery = RegistrationRecovery(getattr(source, "acquisition_stamp", None))
    if task_stream:
        decisions.recovery = recovery
    stop = Event()
    pipeline_ready = Event()
    latest = Latest(decisions.builder.targets)
    history = StateHistory(decisions.pads)
    from .lab_initialization import Initialization, SAMPLES
    setup = Initialization(decisions, output, setup_only=setup_only) if task_stream or setup_only else None
    clock = DecisionClock(decisions, task_stream=task_stream, setup=setup)
    timings = defaultdict(list)
    counts = Counter()
    pose_counts = Counter()
    summary = dict(execution_disabled=not task_stream, task_stream=task_stream, status="stream_end", task_success=None,
                   observations=0, previews=0, observation_errors=0, missed_ticks=0)

    def poll():
        while not stop.is_set():
            history.add(*decisions.reader.sample(time.monotonic_ns()))
            stop.wait(.005)

    def perceive():
        pipeline = build_pipeline()
        if task_stream:
            for tracker in getattr(pipeline, "pipelines", {}).values():
                estimator = getattr(tracker, "estimator", None)
                if estimator is not None:
                    estimator.register = recovery.wrap(estimator.register)
        pipeline_ready.set()
        frames = 0
        with (output / "perception.jsonl").open("x") as log:
            for frame in source:
                if stop.is_set():
                    break
                start = time.monotonic_ns()
                poses = pipeline.process_frame(frame)
                elapsed = (time.monotonic_ns() - start) / 1e6
                latest.publish(frame, poses, elapsed)
                for key, pose in poses.items():
                    pose_counts[f"{key}.{pose.status.value}"] += 1
                stages = getattr(pipeline, "stage_ms", {})
                for key, value in stages.items():
                    timings[key].append(value)
                timings["perception"].append(elapsed)
                print(json.dumps(dict(**pose_record(frame, poses), processing_ms=elapsed,
                                      stage_ms=stages), allow_nan=False), file=log, flush=True)
                frames += 1
                if limit and frames >= limit:
                    break
        return frames

    with ThreadPoolExecutor(max_workers=2) as workers, (output / "frames.jsonl").open("x") as log:
        reader = workers.submit(poll)
        worker = workers.submit(perceive)
        try:
            viewer = None
            if visualize:
                from .lab_view import start_view
                viewer = start_view(decisions, output)
            due = started = time.monotonic_ns()
            report_at = started + 5_000_000_000
            setup_issues = Counter()
            longest = 0
            last_decision = first_decision = None
            paused = False
            packet = None
            while True:
                waiting = task_stream and setup.phase == "ready" and clock.session is None
                due = latest.wait_tick(packet, due, stop, waiting_for_arm=waiting)
                if reader.done():
                    reader.result()
                done = worker.done()
                if done:
                    worker.result()
                packet = latest.read()
                now = time.monotonic_ns()
                # A READY camera frame can arrive just before its matching robot sample.
                if (task_stream and packet is not None and packet.tracked >= 2 and not done
                        and history.wait_for_bracket(packet.frame.acquisition_monotonic_ns, now,
                                                     task=decisions.episode.task, waiting_for_arm=waiting)):
                    current = latest.read()
                    if current.generation != packet.generation:
                        packet = current
                    end_wait = time.monotonic_ns()
                    timings["alignment_wait"].append((end_wait - now) / 1e6)
                    now = end_wait
                if setup and setup.deadline is None and pipeline_ready.is_set():
                    setup.deadline = now + setup.timeout_ns
                missed = max(0, (now - due) // PERIOD)
                summary["missed_ticks"] += missed
                due += (missed + 1) * PERIOD
                # Never run multiple late ticks back-to-back to repay a backlog.
                if missed or due - now < PERIOD // 2:
                    due = now + PERIOD
                if missed:
                    decisions.reset_history()
                record = (recovery.tick(clock, packet, history, now) if task_stream
                          else clock.tick(packet, history, now))
                counts[record["scheduler"]] += 1
                if setup and setup.phase in ("initial", "rechecking") and pipeline_ready.is_set():
                    longest = max(longest, len(setup.samples))
                    issue = record.get("observation_error")
                    if issue:
                        setup_issues[str(issue)] += 1
                    elif len(setup.samples) == SAMPLES:
                        setup_issues["window failed stability checks"] += 1
                    if now >= report_at:
                        print(f"REACH SETUP {setup.phase}" if decisions.episode.task == "reach" else "SETUP",
                              f"samples={len(setup.samples)}/{SAMPLES} best={longest}",
                              "recent issues", setup_issues.most_common(3), flush=True)
                        setup_issues.clear()
                        report_at = now + 5_000_000_000
                if "observation" in record:
                    if first_decision is None:
                        first_decision = now
                        summary["startup_ms"] = (now - started) / 1e6
                    if paused:
                        timings["recovery_gap"].append((now - last_decision) / 1e6)
                        paused = False
                    if last_decision is not None:
                        timings["decision_interval"].append((now - last_decision) / 1e6)
                    last_decision = now
                    timings["observation_age"].append(record["age_ms"])
                    timings["decision"].append(record["decision_ms"])
                    if "policy_ms" in record:
                        timings["policy"].append(record["policy_ms"])
                    summary["observations"] += 1
                elif last_decision is not None:
                    paused = True
                summary["previews"] += int("preview" in record)
                summary["observation_errors"] += int("observation_error" in record)
                write_frame(log, record, decisions)
                if viewer and packet:
                    viewer.send(packet, clock.tcp_base, record, setup, latest.count)
                if setup_only and setup.phase == "ready":
                    summary["status"] = "setup_complete"
                    break
                if decisions.episode.terminal:
                    summary.update(status=decisions.episode.terminal, task_success=record["episode"]["task_success"])
                    break
                if done:
                    if setup and setup.phase != "ready":
                        raise RuntimeError("Camera stream ended during setup")
                    if limit and worker.result() >= limit:
                        summary["status"] = "frame_limit"
                    break
        finally:
            stop.set()
            source.request_stop()
            if viewer:
                viewer.close()
        reader.result()
        summary["frames"] = worker.result()
    summary["effective_hz"] = ((summary["observations"] - 1) * 1e9 / (now - first_decision)
                               if first_decision is not None and now > first_decision else None)
    summary.update(decisions.episode.report())
    if task_stream:
        summary.update(recovery.report(now), step_limit=clock.step_limit,
                       post_success_steps=clock.post_success_steps,
                       success_confirmed_step=clock.confirmed_step)
        summary["executed_steps"] = (history.progress[1] if history.progress and clock.session
                                     and history.session == clock.session[0]
                                     and history.progress[0] == clock.start_sequence else None)
    summary.update(scheduler=dict(counts), pose_status=dict(pose_counts), timing_ms=percentiles(timings),
                   dropped_camera_frames=source.dropped_frames)
    return summary
