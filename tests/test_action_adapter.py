import json

import numpy as np
import pytest

from panda_deployment.action_adapter import ActionAdapter, ControlScheduler, TimedAction, robotiq_rpr
from panda_deployment.control_protocol import PERIOD_NS, REACH_TASK, RobotMeasurement
from panda_deployment.policy import CONTROLLER, FORMAT, NATIVE_CONTRACT, TASK
from scripts import dry_run_sac_control as dry

START = 1_000_000_000
MS = 1_000_000
CAMERA = "synthetic_camera"


def test_target_accumulates_and_transforms_from_policy_world_to_base():
    base_to_world = np.array([[0, -1, 0, 0], [1, 0, 0, 0.1], [0, 0, 1, 0], [0, 0, 0, 1]])
    adapter = ActionAdapter(base_to_world)
    first = adapter.preview([1, -0.5, 0.25, -0.25], seed_tcp_world_m=(0.2, 0.6, 0.25))
    np.testing.assert_allclose(first.delta_policy_world_m, (0.005, -0.0025, 0.00125))
    np.testing.assert_allclose(first.accumulated_target_world_m, (0.205, 0.5975, 0.25125))
    np.testing.assert_allclose(first.candidate_target_base_m, (0.4975, -0.205, 0.25125))
    assert first.candidate_gripper_command == -0.25
    assert first.simulated_gripper_driver == pytest.approx(0.3075)
    assert first.candidate_robotiq_rpr == 96
    assert first.execution_disabled and first.candidate_ee_target_base_m is None
    assert adapter.target_world_m is None
    adapter.accept(first)
    second = adapter.preview([1, -0.5, 0.25, -0.25], seed_tcp_world_m=(-0.2, 0.8, 0.3))
    np.testing.assert_allclose(second.accumulated_target_world_m, (0.21, 0.595, 0.2525))
    assert adapter.target_world_m == first.accumulated_target_world_m
    adapter.reset()
    assert adapter.preview([0, 0, 0, 0], seed_tcp_world_m=(0, 0.6, 0.2)).accumulated_target_world_m == (0, 0.6, 0.2)


@pytest.mark.parametrize("sign", [1, -1])
def test_reach_repairs_direction_within_the_previous_and_measured_caps(sign):
    adapter = ActionAdapter(np.eye(4), policy_task=REACH_TASK)
    measured = np.array([0.1, 0.6, 0.2])
    commanded = measured + [0, sign * 0.0007, 0.0003]
    previous = measured + [-0.0006, 0, 0]
    adapter.target_world_m = tuple(previous)
    budget = 0.001
    proposal = adapter.preview([1, sign * 0.2, 0, -0.5], seed_tcp_world_m=measured, max_increment_m=budget)
    assert sign * (proposal.accumulated_target_world_m[1] - commanded[1]) < 0
    target = adapter.guard_reach_target(proposal, measured, commanded, budget)
    delta = np.asarray(target.accumulated_target_world_m) - measured
    assert delta[0] > 1e-6 and sign * delta[1] > 0.0007 + 1e-6
    assert delta[2] == 0
    assert np.linalg.norm(delta) <= budget
    assert np.linalg.norm(np.asarray(target.accumulated_target_world_m) - previous) <= budget
    assert target.candidate_robotiq_rpr == proposal.candidate_robotiq_rpr
    assert target.delta_policy_world_m == proposal.delta_policy_world_m
    assert adapter.target_world_m == tuple(previous)


def test_reach_advances_other_axes_when_one_axis_is_at_the_training_limit():
    adapter = ActionAdapter(np.eye(4), policy_task=REACH_TASK)
    measured = np.array([0.49975, 0.6, 0.2])
    commanded = np.array([0.5, 0.60055, 0.2])
    budget = 0.0007
    proposal = adapter.preview([1, 0.5, 0, 0], seed_tcp_world_m=measured, max_increment_m=budget)
    candidate = adapter.guard_reach_target(proposal, measured, commanded, budget)
    target = np.asarray(candidate.accumulated_target_world_m)
    assert target[0] == commanded[0]
    assert target[1] > commanded[1] + 1e-6
    assert target[2] == measured[2]
    assert np.linalg.norm(target - measured) <= budget


def test_reach_refuses_to_amplify_a_component_to_catch_commanded_tcp():
    adapter = ActionAdapter(np.eye(4), policy_task=REACH_TASK)
    measured = np.array([0.1, 0.6, 0.2])
    commanded = measured + [0, 0.0002, 0]
    budget = 0.001
    proposal = adapter.preview([1, 0.001, 0, 0], seed_tcp_world_m=measured, max_increment_m=budget)
    with pytest.raises(ValueError, match="reach_target_direction_infeasible"):
        adapter.guard_reach_target(proposal, measured, commanded, budget)


def test_reach_action_rebases_on_measured_pad_midpoint_and_preserves_increment_limit():
    world_from_base = np.array([[0, -1, 0, 0], [1, 0, 0, 0.16], [0, 0, 1, 0], [0, 0, 0, 1]])
    ee_from_tcp = np.eye(4)
    ee_from_tcp[2, 3] = -0.10
    adapter = ActionAdapter(world_from_base, ee_from_tcp=ee_from_tcp, policy_task=REACH_TASK)
    first = RobotMeasurement(1, (0.50, 0.05, 0.30), (0, 0, 0, 1), (0,) * 7, (0,) * 7, (0,) * 6, 0.04)
    second = RobotMeasurement(2, (0.52, 0.08, 0.30), (0, 0, 0, 1), (0,) * 7, (0,) * 7, (0,) * 6, 0.04)
    action = [0.4, -0.5, 0.25, 0]
    proposed = adapter.preview(action, measurement=first)
    np.testing.assert_allclose(proposed.delta_policy_world_m, (0.04, -0.05, 0.025))
    np.testing.assert_allclose(proposed.accumulated_target_world_m, (-0.01, 0.61, 0.225))
    np.testing.assert_allclose(proposed.candidate_ee_target_base_m, (0.45, 0.01, 0.325))
    assert proposed.candidate_robotiq_rpr == 128 and proposed.simulated_gripper_driver is None
    adapter.accept(proposed)
    with pytest.raises(ValueError, match="measured TCP"):
        adapter.preview(action)
    rebased = adapter.preview(action, measurement=second)
    np.testing.assert_allclose(rebased.accumulated_target_world_m, (-0.04, 0.63, 0.225))
    budget = 0.005
    capped = adapter.preview(action, measurement=second, max_increment_m=budget)
    assert capped.target_rate_limited
    assert np.linalg.norm(np.subtract(capped.accumulated_target_world_m, proposed.accumulated_target_world_m)) == pytest.approx(budget)
    clipped = adapter.preview([1, 1, 1, -1], seed_tcp_world_m=(0.49, 0.96, 0.45))
    assert clipped.training_target_clipped and clipped.candidate_robotiq_rpr == 0
    assert clipped.accumulated_target_world_m == pytest.approx((0.5, 1, 0.5))
    assert adapter.target_world_m == proposed.accumulated_target_world_m


@pytest.mark.parametrize(("action", "position"), [(-2, 0), (-1, 0), (-0.5, 64), (0, 128), (0.5, 191), (1, 255), (2, 255)])
def test_robotiq_rpr_is_an_absolute_clipped_position(action, position):
    assert robotiq_rpr(action) == position


def test_robotiq_rpr_rejects_nonfinite_action():
    with pytest.raises(ValueError, match="finite"):
        robotiq_rpr(float("nan"))


def test_training_clip_and_rolled_end_effector_tcp_offset():
    ee_from_tcp = np.eye(4)
    ee_from_tcp[:3, 3] = (0.02, 0, 0)
    quarter_turn = (0, 0, np.sqrt(0.5), np.sqrt(0.5))
    sample = RobotMeasurement(START, (0.499, 0.6, 0.3), tuple(map(float, quarter_turn)),
                              (0,) * 7, (0,) * 7, (0,) * 6, 0.04)
    adapter = ActionAdapter(np.eye(4), ee_from_tcp=ee_from_tcp)
    candidate = adapter.preview([1, 0, 0, 1], measurement=sample)
    assert candidate.training_target_clipped and candidate.execution_disabled
    np.testing.assert_allclose(candidate.actual_ee_base_m, (0.499, 0.6, 0.3))
    np.testing.assert_allclose(candidate.actual_tcp_base_m, (0.499, 0.62, 0.3))
    np.testing.assert_allclose(candidate.candidate_target_base_m, (0.5, 0.62, 0.3))
    np.testing.assert_allclose(candidate.candidate_ee_target_base_m, (0.5, 0.6, 0.3))
    adapter.accept(candidate)
    changed = RobotMeasurement(START + PERIOD_NS, sample.ee_position_base_m, (0, 0, 0, 1),
                               (0,) * 7, (0,) * 7, (0,) * 6, 0.04)
    followup = adapter.preview([0, 0, 0, 0], measurement=changed)
    assert followup.candidate_ee_quaternion_base_xyzw == candidate.candidate_ee_quaternion_base_xyzw
    np.testing.assert_allclose(followup.actual_tcp_base_m, (0.519, 0.6, 0.3))


@pytest.mark.parametrize("action", [[1, 0, 0], [[0, 0, 0, 0]], [1.01, 0, 0, 0],
                                   [0, 0, float("nan"), 0], [0, 0, 0, float("inf")],
                                   ["1", 0, 0, 0], [True, 0, 0, 0]])
def test_invalid_action_cannot_advance_target(action):
    adapter = ActionAdapter(np.eye(4))
    with pytest.raises(ValueError):
        adapter.preview(action, seed_tcp_world_m=(0, 0.6, 0.2))
    assert adapter.target_world_m is None


def action(seq, offset_ms, *, source=(CAMERA, 0)):
    return TimedAction(source, seq, START + offset_ms * MS, {})


def test_scheduler_latest_only_sequence_and_expiry():
    scheduler = ControlScheduler(START)
    first, superseded, latest = action(1, 0), action(2, 12), action(3, 45)
    scheduler.offer(first)
    assert scheduler.tick(START).sample is first
    assert scheduler.offer(superseded) == (None, None)
    assert scheduler.tick(START + 49 * MS) is None
    assert scheduler.offer(latest) == (superseded, "superseded_action")
    assert scheduler.offer(action(3, 46))[1] == "duplicate_or_out_of_order_action"
    assert scheduler.offer(action(1, 44, source=(CAMERA, 1)))[1] == "out_of_order_action_timestamp"
    assert scheduler.tick(START + 50 * MS).sample is latest
    old = action(4, 60)
    scheduler.offer(old)
    tick = scheduler.tick(START + 200 * MS)
    assert tick.sample is old and tick.rejection == "expired_action" and tick.missed_cycles == 3
    assert scheduler.tick(START + 250 * MS).rejection == "no_new_action"


def test_late_tick_cannot_create_back_to_back_control_events():
    scheduler = ControlScheduler(START)
    scheduler.offer(action(1, 40))
    assert scheduler.tick(START + 45 * MS).sample.sequence == 1
    scheduler.offer(action(2, 49))
    assert scheduler.tick(START + 50 * MS).rejection == "control_tick_too_close"
    scheduler.offer(action(3, 90))
    assert scheduler.tick(START + 100 * MS).sample.sequence == 3


def log_record(seq, ms, *, receive_ms=None, epoch=0, legacy=False, source_session="test_reader"):
    seen_ms = ms - 5 if receive_ms is None else receive_ms
    observation = [0.0, 0.6, 0.2] + [0.0] * 36
    policy = {
        "execution_mode": "inference_only", "task": TASK, "action": [1.0, 0, 0, -0.2],
        "action_valid": True, "observation_valid": True, "calibration_status": "uncalibrated",
        "observation": observation, "policy_frame_age_ms": 3.0, "policy_inference_ms": 2.0,
        "robot_state": {"status": "ok", "frame": "robot_base", "failure_code": None,
                        "tcp_reference": "ee_proxy", "robot_state_sequence": seq, "reader_session_id": source_session,
                        "robot_state_receive_monotonic_ns": START + seen_ms * MS,
                        "perception_receive_monotonic_ns": START + (ms - 5) * MS,
                        "tcp_world_m": [0.0, 0.6, 0.2], "raw_pose7": [0.0, 0.6, 0.2, 0, 0, 0, 0.04]},
    }
    if not legacy:
        policy["action_ready_monotonic_ns"] = START + ms * MS
    return {"frame_number": seq, "frame_id": CAMERA, "stream_epoch": epoch, "policy": policy}


def replay(records, *, max_age_ms=100):
    calibration = {"status": "uncalibrated", "reference": "synthetic fixture", "camera_frame": CAMERA,
                   "T_policy_world_base": np.eye(4).tolist()}
    return list(dry.replay(map(json.dumps, records), calibration, max_age_ms * MS))


def test_dry_run_latest_only_freshness_offline_clock_and_state_association():
    rows = replay([log_record(1, 0, legacy=True), log_record(2, 20), log_record(3, 40),
                   log_record(3, 46), log_record(4, 170, receive_ms=40), log_record(1, 210, epoch=1)])
    by_line = {r["line"]: r for r in rows if "line" in r}
    assert by_line[1]["action_timestamp_source"] == "estimated_legacy_action_ready"
    assert by_line[1]["safety_status"] == "diagnostic_unverified_calibration"
    assert by_line[1]["candidate_ee_target_base_m"] is None
    assert by_line[1]["state_age"] == pytest.approx(0.005)
    assert by_line[1]["tracking_error_m"] == pytest.approx(0.005)
    assert by_line[1]["tracking_reference"] == "ee_proxy"
    assert by_line[2]["rejection_reason"] == "superseded_action"
    assert by_line[3]["scheduled_tick_ns"] == START + 50 * MS
    assert by_line[3]["accumulated_target_world_m"][0] == pytest.approx(0.01)
    assert by_line[3]["robot_state"]["robot_state_sequence"] == 3 and len(by_line[3]["observation"]) == 39
    assert by_line[4]["rejection_reason"] == "duplicate_or_out_of_order_action"
    assert by_line[5]["rejection_reason"] == "stale_or_future_robot_state"
    assert by_line[5]["accumulated_target_world_m"] is None
    assert by_line[6]["accumulated_target_world_m"][0] == pytest.approx(0.005)
    assert sum(r["missed_control_cycles"] for r in rows) == 3
    assert all(r["execution_disabled"] for r in rows)


def test_dry_run_30_hz_inputs_use_fixed_20_hz_ticks():
    rows = replay([log_record(i, round((i - 1) * 1000 / 30)) for i in range(1, 31)])
    good = [row for row in rows if row["safety_status"] == "diagnostic_unverified_calibration"]
    assert len(good) == 21  # Inclusive tick at the replay's end after the last arrival.
    assert np.diff([row["scheduled_tick_ns"] for row in good]).tolist() == [PERIOD_NS] * 20
    assert good[-1]["accumulated_target_world_m"][0] == pytest.approx(0.005 * len(good))


def test_replay_drops_accumulated_push_target_on_controller_session_change():
    inputs = [log_record(1, 0), log_record(2, 50), log_record(3, 100)]
    for row, controller in zip(inputs, ("before-reset", "before-reset", "after-reset")):
        row["policy"]["robot_state"]["controller_session_id"] = controller
    targets = [row["accumulated_target_world_m"][0] for row in replay(inputs)
               if row["safety_status"] == "diagnostic_unverified_calibration"]
    assert targets == pytest.approx([0.005, 0.010, 0.005])


def test_reach_replay_uses_125ms_ticks_and_rejects_mixed_push_log():
    inputs = [log_record(1, 0), log_record(2, 50), log_record(3, 125), log_record(4, 250)]
    for row in inputs[:3]:
        row["policy"]["task"] = REACH_TASK
    inputs[1]["policy"].update(decision_skipped=True, action=None, action_valid=False)
    inputs[2]["policy"]["observation"][0] = 0.01
    inputs[2]["policy"]["robot_state"]["tcp_world_m"][0] = 0.01
    calibration = {"status": "uncalibrated", "reference": "synthetic fixture", "camera_frame": CAMERA,
                   "T_policy_world_base": np.eye(4).tolist()}
    rows = list(dry.replay(map(json.dumps, inputs), calibration, 100 * MS, policy_task=REACH_TASK))
    by_line = {row["line"]: row for row in rows if "line" in row}
    assert set(by_line) == {1, 3, 4}
    assert by_line[3]["scheduled_tick_ns"] - by_line[1]["scheduled_tick_ns"] == 125 * MS
    assert by_line[1]["accumulated_target_world_m"][0] == pytest.approx(0.10)
    assert by_line[3]["accumulated_target_world_m"][0] == pytest.approx(0.11)
    assert by_line[4]["rejection_reason"] == "policy_contract_unavailable"


def test_dry_run_policy_failure_clears_an_undelivered_action():
    lost = log_record(3, 35, legacy=True)
    lost["policy"].update(action=None, action_valid=False, failure_code="invalid_pose",
                          policy_frame_age_ms=None, policy_inference_ms=None)
    rows = replay([log_record(1, 0), log_record(2, 20), lost, log_record(4, 60)])
    by_line = {r["line"]: r for r in rows if "line" in r}
    assert by_line[2]["rejection_reason"] == "policy_input_invalidated"
    assert by_line[3]["rejection_reason"] == "invalid_pose"
    assert by_line[4]["accumulated_target_world_m"][0] == pytest.approx(0.01)


def test_dry_run_cli_checks_recorded_manifest_and_uses_exclusive_output(tmp_path):
    input_file = tmp_path / "live_results.jsonl"
    original = json.dumps(log_record(1, 0)) + "\n"
    input_file.write_text(original)
    calibration = {"status": "uncalibrated", "reference": "synthetic fixture", "camera_frame": CAMERA,
                   "T_policy_world_base": np.eye(4).tolist()}
    manifest = {"format": FORMAT, "controller": CONTROLLER, "policy_hz": 20, "inference": "tanh_mean",
                "source_contract": NATIVE_CONTRACT, "environment": {"robot": "panda", "task": TASK,
                "backend": "mjx-jax", "clock": "policy20", "action_scale": 0.005}}
    data = {"policy": {"artifact_manifest": manifest, "inputs": {"calibration": calibration}}}
    metrics = tmp_path / "live_metrics.json"
    metrics.write_text(json.dumps(data))
    output = tmp_path / "adapter.jsonl"
    args = ["--input", str(input_file), "--output", str(output)]
    assert dry.main(args) == 0
    assert json.loads(output.read_text())["candidate_gripper_command"] == -0.2
    assert dry.main(args) == 1 and input_file.read_text() == original
    manifest["policy_hz"] = 8
    metrics.write_text(json.dumps(data))
    assert dry.main(["--input", str(input_file)]) == 1
