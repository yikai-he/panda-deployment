#!/usr/bin/env python3
"""Send one synthetic SAC probe through private IPC and verify Mock feedback."""

import argparse
import json
import math
import sys
import time
from dataclasses import asdict
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from panda_deployment.action_adapter import ActionAdapter, ControlScheduler, TimedAction
from panda_deployment.control_protocol import CommandReceipt, RobotCommand, decode, encode
from panda_deployment.robot_state import read_ipc_text, read_snapshot, write_ipc_text
from panda_deployment.sac_mock_bridge import current_mock_state
from panda_deployment.sac_mock_ros import COMMAND_FILE, DEFAULT_NAMESPACE, MOCK_LIMITS, RECEIPT_FILE, mock_topics


def wait_for(predicate, timeout_s, description):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            result = predicate()
        except FileNotFoundError:
            pass
        else:
            if result is not None:
                return result
        time.sleep(0.01)
    raise TimeoutError(f"timed out waiting for {description}")


def run_probe(directory, namespace):
    state_topic = mock_topics(namespace)[0]
    initial = current_mock_state(directory, state_topic)
    now_ns = time.monotonic_ns()
    scheduler = ControlScheduler(now_ns)
    scheduler.offer(TimedAction(("synthetic_mock", 0), 1, now_ns, {"action": [0.4, 0, 0, 0]}))
    sample = scheduler.tick(now_ns).sample
    # Identity transforms here describe the synthetic scene only.
    adapter = ActionAdapter(np.eye(4), ee_from_tcp=np.eye(4))
    candidate = adapter.preview(sample.record["action"], measurement=initial.measurement)
    command = RobotCommand(initial.session_id, now_ns, time.time_ns(), MOCK_LIMITS.max_command_validity_ns,
                           candidate.candidate_ee_target_base_m, candidate.candidate_ee_quaternion_base_xyzw)
    write_ipc_text(directory, COMMAND_FILE, encode(command))

    def matching_receipt():
        receipt = decode(read_ipc_text(directory, RECEIPT_FILE))
        if (isinstance(receipt, CommandReceipt) and receipt.session_id == initial.session_id
                and receipt.command_session_id == command.session_id and receipt.command_sequence == command.sequence):
            return receipt
        return None

    receipt = wait_for(matching_receipt, 2, "Mock command receipt")
    if not receipt.accepted:
        raise RuntimeError(f"Mock rejected candidate: {receipt.reason}")
    adapter.accept(candidate)

    def read_state():
        snapshot = read_snapshot(directory, topic=state_topic)
        if snapshot["reader_status"] == "receiving" and not snapshot["message_error"]:
            state = decode(snapshot["controller_state"])
            if state.session_id == initial.session_id:
                return state
        return None

    def matching_position():
        state = read_state()
        if (state and state.valid and state.sequence > initial.sequence
                and math.dist(state.measurement.ee_position_base_m, command.target_ee_position_base_m) < 1e-6):
            return state
        return None

    feedback = wait_for(matching_position, 2, "synthetic EE position feedback")

    def watchdog_fault():
        state = read_state()
        if state and state.controller_status == "fault":
            if state.fault_reason != "command_watchdog_timeout":
                raise RuntimeError(f"unexpected Mock fault: {state.fault_reason}")
            return state
        return None

    fault = wait_for(watchdog_fault, 2, "Mock watchdog fault after the probe")
    return {"backend": "mock", "candidate": asdict(candidate), "receipt": asdict(receipt),
            "synthetic_feedback": asdict(feedback), "safety_status": asdict(fault)}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--state-dir", required=True, type=Path)
    parser.add_argument("--mock-namespace", default=DEFAULT_NAMESPACE)
    args = parser.parse_args(argv)
    try:
        print(json.dumps(run_probe(args.state_dir, args.mock_namespace), indent=2, allow_nan=False))
    except (OSError, RuntimeError, TypeError, ValueError) as exc:
        print(f"SAC Mock probe: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
