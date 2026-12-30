"""Opti telemetry. Retain Franky RobotState values, never a robot handle."""
from collections import deque
from contextlib import suppress
import json
import logging
import math
from queue import Full, Queue
from threading import Event, Thread

import numpy as np

from .franky_readonly import _error_names
from .franky_motion import commanded_pose
from .threshold_report import threshold_report
from .gripper import gripper_width
from .hammer_shadow import DescentScreen, summarize
from .lab_tasks import HAMMER_POLICY
from .perception.transforms import rotation_xyzw, validate_transform

LOG = logging.getLogger("rosout.panda_hardware")
VECTORS = dict(O_F_ext_hat_K=6, K_F_ext_hat_K=6, tau_ext_hat_filtered=7,
               cartesian_contact=6, cartesian_collision=6, joint_contact=7, joint_collision=7)


def _row(sample, end, adapter):
    now, stamp, raw, grip, step, sequence, target = sample
    row = dict(monotonic_ns=now, unix_ns=stamp, relative_ms=(now-end)/1e6,
               accepted_steps=step, command_sequence=sequence, target_tcp_base_m=target,
               robot_ms=None, robot_mode=None, current_errors=None, last_motion_errors=None,
               ee_base_m=None, ee_xyzw=None, ee_z_axis_base=None, tilt_deg=None,
               width_m=None, tcp_base_m=None, tcp_z_error_mm=None)
    # A missing SDK field or invalid pose must not hide independent contact flags.
    for key, size in VECTORS.items():
        row[key] = None
        with suppress(Exception):
            values = tuple(map(float, getattr(raw, key)))
            if len(values) == size:
                row[key] = [v if math.isfinite(v) else None for v in values]
    for key in ("current_errors", "last_motion_errors"):
        with suppress(Exception):
            row[key] = _error_names(getattr(raw, key))
    with suppress(Exception):
        row["robot_ms"] = int(raw.time.to_msec())
    with suppress(Exception):
        row["robot_mode"] = str(raw.robot_mode.name)
    with suppress(Exception):
        row["gripper"] = {k: int(grip["registers"][k]) for k in ("gPR", "gPO", "gOBJ")}
    with suppress(Exception):
        row["width_m"] = gripper_width(grip, now, dynamic=adapter.pads is not None, policy=adapter.policy_task)
    with suppress(Exception):
        pose = validate_transform(np.asarray(raw.O_T_EE, dtype=float).reshape(4, 4, order="F"))
        axis = pose[:3, 2]
        row.update(ee_base_m=pose[:3, 3].tolist(), ee_xyzw=rotation_xyzw(pose[:3, :3]).tolist(),
                   ee_z_axis_base=axis.tolist(), tilt_deg=math.degrees(math.atan2(math.hypot(*axis[:2]), axis[2])))
        if adapter.pads is None or row["width_m"] is not None:
            tcp = adapter.tcp_position_base(row["ee_base_m"], row["ee_xyzw"], width=row["width_m"])
            row["tcp_base_m"] = tcp
            if target is not None and tcp is not None:
                row["tcp_z_error_mm"] = 1000 * (tcp[2] - target[2])
    with suppress(Exception):
        commanded, _ = commanded_pose(raw)
        row["commanded_base_m"] = commanded
        row["tracking_mm"] = 1000 * math.dist(row["ee_base_m"], commanded)
    return row


def _feedback_rows(feedback, policy):
    """Report each Opti callback, including changes between two arm polls."""
    previous = None
    for sample in feedback:
        stamp = sample["host_observed_monotonic_ns"]
        registers = sample["registers"]
        width = gripper_width(sample, stamp, dynamic=True, policy=policy)
        position = registers["gPO"]
        yield dict(feedback_ns=stamp, **registers, problem=sample.get("problem"),
                   width_estimated_m=width, gPO_delta=None if previous is None else position - previous)
        previous = position


class ContactTrace:
    """Bounded history plus any existing brake reads and up to ten subsequent fault reads."""

    def __init__(self, directory, adapter):
        self.directory, self.adapter = directory, adapter
        self.publish_report = self.failed_result = None
        self.history = deque(maxlen=512)
        self.target = self.tail = None
        self.screen = DescentScreen()
        self.warning = None
        self.queue = Queue(maxsize=2)
        self.worker = Thread(target=self._write, name="contact-trace", daemon=True)
        self.worker.start()

    def capture(self, controller, now, stamp):
        diag = controller.diagnostics
        if not diag.open and self.tail is None:
            return
        target = self.target if controller.submitted_target_ee_base_m is not None else None
        sample = (now, stamp, controller.raw, controller.gripper_sample, diag.accepted,
                  controller.command.sequence if controller.command else None, target)
        if diag.open:
            self._end_tail()
            self.history.append(sample)
        else:
            samples, ready = self.tail
            if not ready.is_set() and len(samples) < 10:
                samples.append(sample)
            if len(samples) == 10 or ready.is_set():
                self._end_tail()

    def observe_hammer(self, sample, diag):
        """Use the validated pose and the same raw snapshot retained for the trace."""
        if self.warning is not None or not self.history:
            return
        try:
            now, _, raw, grip, step, sequence, target = self.history[-1]
            width = gripper_width(grip, now, dynamic=True, policy=diag.policy)
            gap = None
            if target is not None and width is not None:
                tcp = self.adapter.tcp_position_base(sample.ee_position_base_m,
                                                     sample.ee_quaternion_base_xyzw, width=width)
                gap = (tcp[2] - target[2]) * 1000
            wrench = getattr(raw, "O_F_ext_hat_K", None)
            if wrench is not None:
                wrench = tuple(map(float, wrench))
            vz = self.screen.observe(dict(robot_ms=sample.robot_time_ms, robot_mode=sample.robot_mode,
                                          current_errors=sample.current_errors, command_sequence=sequence,
                                          joint_collision=raw.joint_collision, cartesian_collision=raw.cartesian_collision,
                                          ee_base_m=sample.ee_position_base_m, tcp_z_error_mm=gap,
                                          O_F_ext_hat_K=wrench))
            if vz is not None:
                self.warning = dict(monotonic_ns=now, robot_ms=sample.robot_time_ms, accepted_steps=step,
                                    command_sequence=sequence, fz_n=float(wrench[2]), gap_mm=gap, vz_mm_s=vz)
                diag.event("WARNING", "hammer_descent_shadow", advisory_only=True, **self.warning)
        except Exception:
            self.screen.reset_window()
            diag.diagnostic_errors += 1

    def _end_tail(self):
        if self.tail is not None:
            self.tail[1].set()
            self.tail = None

    def finish(self, controller, end, stage, reason, requested, confirmed):
        diag = controller.diagnostics
        self.target = None
        warning, self.warning = self.warning, None
        self.screen = DescentScreen()
        feedback = list(getattr(diag, "gripper_feedback", ()))
        result, self.failed_result = self.failed_result, None
        if not self.history and not feedback and controller.status != "fault":
            return
        meta = dict(session=diag.session, policy=diag.policy, start_ns=diag.start, end_ns=end,
                    stage=stage, status=controller.status, reason=reason,
                    stop_requested=requested, stop_confirmed=confirmed, summary_index=len(self.history),
                    force_threshold=controller.limits.force_threshold, torque_threshold=controller.limits.torque_threshold)
        if controller.status == "fault":
            limits = controller.limits
            failure = getattr(diag, "failure", None)
            meta.update(failure_detail=str(failure[1]) if failure else None,
                        sdk_exception=getattr(diag, "sdk_exception", None),
                        start_xyzw=getattr(getattr(controller, "start", None), "ee_quaternion_base_xyzw", None),
                        motion_limits=dict(speed_m_s=limits.max_speed, tracking_mm=1000*limits.tracking_error_limit_m,
                                           angle_deg=math.degrees(limits.stream_orientation_limit_rad),
                                           ee=(limits.workspace_min, limits.workspace_max), tcp=limits.tcp_workspace))
            if result is not None:
                meta.update(result_timestamp_ns=result.timestamp_ns, command_sequence=result.command_sequence)
        self.tail = ([], Event()) if controller.status == "fault" else None
        try:
            if diag.policy == HAMMER_POLICY:
                meta["hammer_shadow"] = warning
            meta["gripper_events"] = list(getattr(diag, "gripper_events", ()))
            self.queue.put_nowait((meta, list(self.history), self.tail, feedback))
        except Full:
            self.tail = None
            LOG.warning("Contact trace queue full, dropping episode")
        self.history.clear()

    def close(self):
        self._end_tail()
        with suppress(Full):
            self.queue.put(None, timeout=0.5)
        self.worker.join(timeout=2)

    def _write(self):
        while True:
            job = self.queue.get()
            if job is None:
                return
            meta, samples, tail, feedback = job
            try:
                if tail is not None:
                    extra, ready = tail
                    ready.wait(timeout=0.25)
                    ready.set()
                    samples.extend(extra)
                rows = [_row(s, meta["end_ns"], self.adapter) for s in samples]
                if "hammer_shadow" in meta:
                    meta["hammer_shadow"] = summarize(meta["hammer_shadow"], rows)
                if self.adapter.pads is not None:
                    meta["gripper_feedback"] = list(_feedback_rows(feedback, meta["policy"]))
                meta["max_host_gap_ms"] = max(((b[0]-a[0])/1e6 for a, b in zip(samples, samples[1:])), default=None)
                meta["peak_abs"] = {
                    key: [max((abs(r[key][i]) for r in rows if r[key] and r[key][i] is not None), default=None)
                          for i in range(size)] for key, size in VECTORS.items()
                }
                path = self.directory / f"contact_{meta['session']}_{meta['start_ns']}.json"
                if meta["status"] == "fault":
                    try:
                        meta["threshold_report"] = threshold_report(meta, rows)
                    except Exception:
                        LOG.exception("Threshold report unavailable")
                try:
                    self.directory.mkdir(parents=True, exist_ok=True)
                    tmp = path.with_suffix(".tmp")
                    tmp.write_text(json.dumps(dict(meta, samples=rows), allow_nan=False))
                    tmp.replace(path)
                    LOG.info("Saved contact trace %s", path)
                    location = str(path)
                except (OSError, ValueError, TypeError):
                    LOG.exception("Contact trace processing failed")
                    location = "not saved"
                if "threshold_report" in meta:
                    text = meta["threshold_report"] + f"\nOpti contact log  {location}"
                    with suppress(OSError):
                        print(text, flush=True)
                    if self.publish_report and "result_timestamp_ns" in meta:
                        try:
                            self.publish_report(json.dumps(dict(session_id=meta["session"],
                                timestamp_ns=meta["result_timestamp_ns"], command_sequence=meta["command_sequence"],
                                report=text)))
                        except Exception:
                            LOG.exception("Cannot relay threshold report")
            except Exception:
                LOG.exception("Contact trace processing failed")
