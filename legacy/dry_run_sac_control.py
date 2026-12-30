#!/usr/bin/env python3
"""Replay existing inference logs through the offline Panda SAC Action Adapter."""

from __future__ import annotations

import argparse
import json
import math
import sys
from contextlib import nullcontext
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from panda_deployment.control_protocol import PERIOD_NS, positive_int
from panda_deployment.action_adapter import ActionAdapter
from panda_deployment.perception.transforms import transform_point
from panda_deployment.policy_artifacts import verify_artifact_contract
from panda_deployment.policy import TASK, checked_observation, task_control
from panda_deployment.robot_state import parse_pose7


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


def load_settings(args):
    metrics_path = args.metrics or args.input.with_name("live_metrics.json")
    metrics = json.loads(metrics_path.read_text(encoding="utf-8")) if args.metrics or metrics_path.exists() else {}
    if not isinstance(metrics, dict) or not isinstance(metrics.get("policy", {}), dict):
        raise ValueError("run metrics must contain an object for policy metadata")
    summary = metrics.get("policy", {})
    manifest = summary.get("artifact_manifest")
    manifest_task = verify_artifact_contract(manifest) if manifest is not None else None
    inputs = summary.get("inputs") or {}
    supplied = yaml.safe_load(args.policy_config.read_text(encoding="utf-8")) if args.policy_config else {}
    if not isinstance(supplied, dict):
        raise ValueError("policy config must be a YAML mapping")
    task = manifest_task or summary.get("task") or supplied.get("task") or TASK
    task_control(task)
    if any(selected is not None and selected != task for selected in (summary.get("task"), supplied.get("task"))):
        raise ValueError("policy config task differs from the recorded run")
    calibration = inputs.get("calibration") or supplied.get("calibration")
    if calibration is None:
        raise ValueError("pass --policy-config for a run without calibration in live_metrics.json")
    if inputs.get("calibration") and supplied:
        keys = ("status", "camera_frame", "T_policy_world_base", "T_base_camera", "T_cad_task_object")
        if any(calibration.get(key) != supplied["calibration"].get(key) for key in keys):
            raise ValueError("policy config calibration differs from the recorded run")
    if calibration.get("status") not in ("calibrated", "uncalibrated") or not calibration.get("camera_frame"):
        raise ValueError("run calibration requires a status and camera_frame")
    state_settings = inputs.get("robot_state") or supplied.get("robot_state", {})
    max_age_s = args.max_state_age_ms / 1000 if args.max_state_age_ms is not None else state_settings.get("max_age_s", 0.20)
    if not math.isfinite(max_age_s) or max_age_s <= 0:
        raise ValueError("replay state age limit must be finite and positive")
    return calibration, max_age_s * 1e9, task


def action_time(policy, state):
    exact = policy.get("action_ready_monotonic_ns")
    if type(exact) is int and 0 < exact < 2**63:
        return exact, "recorded_action_ready"
    receive = state.get("perception_receive_monotonic_ns")
    spans = policy.get("policy_frame_age_ms"), policy.get("policy_inference_ms")
    if type(receive) is int and receive > 0 and all(
        type(dt) in (float, int) and math.isfinite(dt) and dt >= 0 for dt in spans
    ):
        return receive + round(sum(spans) * 1e6), "estimated_legacy_action_ready"
    return None, None


def base_record(row, calibration, line):
    policy = row.get("policy") or {}
    state = policy.get("robot_state") or {}
    stamp, source = action_time(policy, state)
    return {
        "line": line, "frame_id": row.get("frame_id"), "stream_epoch": row.get("stream_epoch"),
        "frame_number": row.get("frame_number"), "action_timestamp_ns": stamp, "action_timestamp_source": source,
        "robot_state": state or None, "observation": policy.get("observation"), "raw_action": policy.get("action"),
        "calibration": {key: calibration.get(key) for key in ("status", "reference", "camera_frame")},
        "delta_policy_world_m": None, "accumulated_target_world_m": None, "candidate_target_base_m": None,
        "candidate_gripper_command": None, "candidate_robotiq_rpr": None,
        "state_age": None, "tracking_error_m": None, "tracking_reference": None,
        "scheduled_tick_ns": None, "missed_control_cycles": 0, "safety_status": "rejected",
        "rejection_reason": None, "execution_disabled": True,
    }


def apply_tick(tick, adapter, timeline, max_state_age_ns):
    if tick.sample is None:
        return {"scheduled_tick_ns": tick.timestamp_ns, "missed_control_cycles": tick.missed_cycles,
                "safety_status": "no_action", "rejection_reason": tick.rejection, "execution_disabled": True}
    row = tick.sample.record
    row.update(scheduled_tick_ns=tick.timestamp_ns, missed_control_cycles=tick.missed_cycles)
    state = row["robot_state"] or {}
    received = state.get("robot_state_receive_monotonic_ns")
    age = tick.timestamp_ns - received if type(received) is int and received > 0 else None
    row["state_age"] = age / 1e9 if age is not None else None
    reason = tick.rejection
    if reason is None:
        state_session = state.get("reader_session_id")
        state_sequence = state.get("robot_state_sequence")
        if (state.get("status") != "ok" or state.get("failure_code") is not None
                or state.get("frame") != "robot_base" or not isinstance(state_session, str) or not state_session
                or type(state_sequence) is not int or state_sequence <= 0):
            reason = "invalid_or_missing_robot_state"
        elif age is None or not 0 <= age <= max_state_age_ns:
            reason = "stale_or_future_robot_state"
        else:
            identity = (tick.sample.source, state_session, state.get("controller_session_id"))
            if identity != timeline.get("identity"):
                adapter.reset()
                timeline.update(identity=identity, last_state_sequence=0)
            if state_sequence < timeline["last_state_sequence"]:
                reason = "out_of_order_robot_state"
            else:
                try:
                    observation = np.asarray(row["observation"])
                    if observation.dtype.kind not in "iuf":
                        raise ValueError("observation must contain real numbers")
                    tcp_world = checked_observation(observation.astype(np.float32))[:3]
                    pose = parse_pose7(state.get("raw_pose7"))
                    reported_tcp = np.asarray(state.get("tcp_world_m"), dtype=np.float64)
                    if reported_tcp.shape != (3,) or not np.allclose(tcp_world, reported_tcp, atol=1e-5, rtol=0):
                        raise ValueError("observation TCP disagrees with reported robot state")
                    candidate = adapter.preview(row["raw_action"], seed_tcp_world_m=tcp_world)
                    observed_tcp_base = transform_point(adapter.base_from_world, tcp_world)
                    if not np.isfinite(observed_tcp_base).all():
                        raise ValueError("observed TCP in robot base must be finite")
                except (TypeError, ValueError, OverflowError) as exc:
                    reason = f"invalid_adapter_input: {exc}"
                else:
                    adapter.accept(candidate)
                    timeline["last_state_sequence"] = state_sequence
                    row.update(candidate.preview_fields())
                    row.update(actual_ee_base_m=pose[:3],
                               observed_tcp_or_proxy_world_m=tcp_world.tolist(),
                               tracking_reference=state.get("tcp_reference", "unverified_tcp"),
                               tracking_error_m=math.dist(candidate.candidate_target_base_m, observed_tcp_base),
                               safety_status="diagnostic_unverified_calibration")
    row["rejection_reason"] = reason
    if reason is not None and tick.rejection is None:
        row["missed_control_cycles"] += 1
    return row


def replay(records, calibration, max_state_age_ns, *, policy_task=TASK):
    adapter = ActionAdapter(calibration["T_policy_world_base"], policy_task=policy_task)
    period_ns = adapter.control.period_ns
    timeline = {}
    scheduler = None
    for line, entry in enumerate(records, 1):
        source_row = json.loads(entry)
        if not isinstance(source_row, dict) or not isinstance(source_row.get("policy") or {}, dict):
            raise ValueError(f"line {line} needs a JSON object with policy fields")
        policy = source_row.get("policy") or {}
        if not isinstance(policy.get("robot_state") or {}, dict):
            raise ValueError(f"line {line} has invalid robot_state metadata")
        if policy.get("decision_skipped") is True and policy.get("task") == policy_task:
            continue
        row = base_record(source_row, calibration, line)
        timestamp = row["action_timestamp_ns"]
        if scheduler is not None and timestamp is not None:
            if scheduler.pending is not None and scheduler.next_tick_ns < timestamp:
                yield apply_tick(scheduler.tick(scheduler.next_tick_ns), adapter, timeline, max_state_age_ns)
            if scheduler.next_tick_ns < timestamp:
                due = scheduler.next_tick_ns + (timestamp - 1 - scheduler.next_tick_ns) // period_ns * period_ns
                yield apply_tick(scheduler.tick(due), adapter, timeline, max_state_age_ns)
        if policy.get("task") != policy_task or policy.get("execution_mode") != "inference_only":
            row["rejection_reason"] = "policy_contract_unavailable"
        elif policy.get("action_valid") is not True or policy.get("observation_valid") is not True:
            row["rejection_reason"] = policy.get("failure_code") or "invalid_recorded_policy_action"
        elif policy.get("calibration_status") != calibration["status"] or row["frame_id"] != calibration["camera_frame"]:
            row["rejection_reason"] = "calibration_metadata_mismatch"
        elif timestamp is None:
            row["rejection_reason"] = "action_timestamp_unavailable"
        if row["rejection_reason"] is not None:
            pending = scheduler.discard_pending() if scheduler is not None else None
            if pending is not None:
                pending.record["rejection_reason"] = "policy_input_invalidated"
                yield pending.record
            yield row
            continue
        try:
            sample = TimedAction((row["frame_id"], row["stream_epoch"]), row["frame_number"], timestamp, row)
        except ValueError as exc:
            row["rejection_reason"] = str(exc)
            yield row
            continue
        if scheduler is None:
            scheduler = ControlScheduler(timestamp, period_ns=period_ns)
        discarded, reason = scheduler.offer(sample)
        if discarded is not None:
            discarded.record["rejection_reason"] = reason
            yield discarded.record
    if scheduler is not None and scheduler.pending is not None:
        yield apply_tick(scheduler.tick(scheduler.next_tick_ns), adapter, timeline, max_state_age_ns)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True, help="existing live_results.jsonl")
    parser.add_argument("--metrics", type=Path, help="defaults to live_metrics.json alongside the input")
    parser.add_argument("--policy-config", type=Path, help="original run YAML if the metrics lack calibration")
    parser.add_argument("--max-state-age-ms", type=float, help="replay-only override of logged state age limit")
    parser.add_argument("--output", type=Path, help="new JSONL file; default is stdout")
    args = parser.parse_args(argv)
    try:
        calibration, max_age_ns, policy_task = load_settings(args)
        with args.input.open(encoding="utf-8") as records:
            destination = nullcontext(sys.stdout) if args.output is None else args.output.open("x", encoding="utf-8")
            with destination as output:
                for row in replay(records, calibration, max_age_ns, policy_task=policy_task):
                    print(json.dumps(row, allow_nan=False), file=output)
    except KeyboardInterrupt:
        return 130
    except (OSError, KeyError, ValueError, TypeError, OverflowError, yaml.YAMLError) as exc:
        print(f"SAC control dry-run: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
