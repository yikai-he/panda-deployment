import json
import shutil
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
import yaml

from panda_deployment.legacy import inference
from panda_deployment.control_protocol import LAB_REACH_TASK, PUSH_TASK, REACH_TASK
from panda_deployment.legacy.inference import PolicyInputs, PolicySession
from panda_deployment.perception.interfaces import TrackingStatus
from panda_deployment.perception.transforms import rotation_matrix_xyzw, rotation_xyzw
from panda_deployment.legacy.artifacts import CubePolicy, PARITY_TOLERANCE, sha256_file
from legacy import replay_perception

from helpers.perception import pair, TEMPLATE

ROOT = Path(__file__).resolve().parents[1]
ARTIFACT = ROOT / "artifacts" / "panda-push-cube-1000448"
REACH_ARTIFACT = ROOT / "artifacts" / "panda-reach-red-cube-1040384"
ACTION = np.array([0.125, -0.5, 0.75, -1.0], dtype=np.float32)


@pytest.fixture
def diagnostic_policy(tmp_path, monkeypatch):
    calls = []

    class MockPolicy:
        metadata = {"model_sha256": "mock"}

        def __init__(self, _artifact, *, expected_task):
            assert expected_task in (PUSH_TASK, REACH_TASK, LAB_REACH_TASK)

        def act(self, observation):
            calls.append(observation.copy())
            return ACTION.copy()

    monkeypatch.setattr(inference, "CubePolicy", MockPolicy)
    config = yaml.safe_load(TEMPLATE.read_text())
    path = tmp_path / "policy.yaml"
    path.write_text(yaml.safe_dump(config))
    return SimpleNamespace(path=path, config=config, calls=calls, actor=MockPolicy)


def test_observation_geometry_float32_layout_and_history(diagnostic_policy):
    config = diagnostic_policy.config
    config["calibration"]["T_base_camera"][0][3] = 0.5
    config["calibration"]["T_cad_task_object"][2][3] = 0.02
    diagnostic_policy.path.write_text(yaml.safe_dump(config))
    session = PolicySession(diagnostic_policy.path, live=False)
    first = session.process(*pair())
    second = session.process(*pair(2, x=0.2))
    observation = diagnostic_policy.calls[0]
    assert observation.shape == (39,) and observation.dtype == np.float32
    np.testing.assert_allclose(observation[:11], [
        0, 0.60, 0.20, 0.60, -0.2, 0.76, 1.02, 0, 0, np.sqrt(0.5), np.sqrt(0.5)
    ])
    np.testing.assert_array_equal(observation[11:18], np.zeros(7))
    np.testing.assert_array_equal(observation[18:36], observation[:18])
    np.testing.assert_allclose(observation[36:], [0, 0.80, 0.02])
    np.testing.assert_array_equal(diagnostic_policy.calls[1][18:36], observation[:18])
    assert first["history_reset_reason"] == "first_policy_step" and second["history_reset_reason"] is None
    assert first["action"] == ACTION.tolist() and first["observation_valid"] and first["action_valid"]
    assert 0 < first["action_ready_monotonic_ns"] <= second["action_ready_monotonic_ns"]
    assert second["inference_interval_ms"] > 0
    assert session.metadata()["inputs"]["robot_state"]["source"] == "manual"


def test_quaternion_xyzw_preserves_training_branch_sign():
    np.testing.assert_array_equal(rotation_xyzw(np.eye(3)), [0, 0, 0, 1])
    angle = -2.7
    c, s = np.cos(angle), np.sin(angle)
    actual = rotation_xyzw([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    np.testing.assert_allclose(actual, [0, -np.sin(angle / 2), 0, -np.cos(angle / 2)])


def test_cube_symmetries_are_the_24_proper_rotations_and_preserve_residual():
    symmetries = inference.CUBE_ROTATIONS
    assert symmetries.shape == (24, 3, 3)
    assert np.unique(symmetries.reshape(24, 9), axis=0).shape[0] == 24
    np.testing.assert_array_equal(np.linalg.det(symmetries), np.ones(24))
    np.testing.assert_array_equal(symmetries @ symmetries.transpose(0, 2, 1),
                                  np.broadcast_to(np.eye(3), symmetries.shape))
    residual_q = np.array([-.018, .046, .022, 1.0])
    residual_q /= np.linalg.norm(residual_q)
    residual = rotation_matrix_xyzw(residual_q)
    for symmetry in symmetries:
        np.testing.assert_array_equal(inference.canonical_reach_cube_quaternion(symmetry), [0, 0, 0, 1])
        np.testing.assert_allclose(inference.canonical_reach_cube_quaternion(residual @ symmetry),
                                   residual_q, atol=1e-14)


def test_cube_canonicalization_is_consistent_across_quaternion_signs_and_face_ties():
    angle = np.pi / 4
    q = np.array([0, 0, np.sin(angle / 2), np.cos(angle / 2)])
    expected = inference.canonical_reach_cube_quaternion(rotation_matrix_xyzw(q))
    assert expected[3] > 0
    for signed_q in (q, -q):
        rotation = rotation_matrix_xyzw(signed_q)
        for symmetry in inference.CUBE_ROTATIONS:
            np.testing.assert_allclose(inference.canonical_reach_cube_quaternion(rotation @ symmetry),
                                       expected, atol=1e-14)


@pytest.mark.parametrize(("task", "opt_in", "enabled"), [
    (REACH_TASK, True, True), (REACH_TASK, False, False), (PUSH_TASK, True, False),
])
def test_cube_canonicalization_changes_only_opted_in_reach_policy_inputs(diagnostic_policy, task, opt_in, enabled):
    config = diagnostic_policy.config
    config.update(task=task, canonicalize_cube_orientation=opt_in)
    config["calibration"]["T_policy_world_base"] = np.eye(4).tolist()
    diagnostic_policy.path.write_text(yaml.safe_dump(config))
    session = PolicySession(diagnostic_policy.path, live=False)

    def process(number, quat, symmetry):
        frame, pose = pair(number, x=number / 100)
        stamp = number * 125_000_000
        residual = rotation_matrix_xyzw(quat)
        pose.T_frame_object[:3, :3] = residual @ symmetry
        raw = pose.T_frame_object.copy()
        record = session.process(replace(frame, timestamp_ns=stamp), replace(pose, timestamp_ns=stamp))
        np.testing.assert_array_equal(pose.T_frame_object, raw)
        np.testing.assert_array_equal(record["T_policy_world_object"], raw)
        raw_quat = rotation_xyzw(raw[:3, :3])
        np.testing.assert_allclose(record["observation"][7:11], quat if enabled else raw_quat, atol=1e-7)
        if enabled:
            np.testing.assert_allclose(record["raw_cube_quaternion_xyzw"], raw_quat)
        else:
            assert "raw_cube_quaternion_xyzw" not in record
        return record["observation"]

    first = process(1, [0, 0, 0, 1], np.diag([-1, 1, -1]))
    second = process(2, [.06, 0, 0, np.sqrt(1 - .06**2)], np.diag([1, -1, -1]))
    np.testing.assert_array_equal(first[:18], first[18:36])
    np.testing.assert_array_equal(second[18:36], first[:18])
    assert second[4:7] == pytest.approx([0.02, 0.2, 1])
    assert second[36:39] == pytest.approx(config["goal"]["position_m"])
    if task == REACH_TASK:
        assert session.metadata()["inputs"]["canonicalize_cube_orientation"] is enabled
    else:
        assert "canonicalize_cube_orientation" not in session.metadata()["inputs"]


def test_lost_reregistration_stream_switch_and_invalid_action_reset_history(diagnostic_policy, monkeypatch):
    session = PolicySession(diagnostic_policy.path, live=False)
    session.process(*pair())
    lost = session.process(*pair(2, status=TrackingStatus.TRACKING_FAILED))
    assert lost["action"] is lost["observation"] is None
    assert lost["failure_code"] == "invalid_pose" and len(diagnostic_policy.calls) == 1
    assert session.process(*pair(3))["history_reset_reason"] == "invalid_pose"
    assert session.process(*pair(4, status=TrackingStatus.REREGISTERED))["history_reset_reason"] == "reregistered"
    assert session.process(*pair(5, epoch=1))["history_reset_reason"] == "stream_changed"
    with monkeypatch.context() as patch:
        patch.setattr(diagnostic_policy.actor, "act", lambda *_: np.array([0, 0, 0, 1.1]))
        failed = session.process(*pair(6, epoch=1))
        assert failed["observation_valid"] and failed["action"] is None and not failed["action_valid"]
        assert failed["failure_code"] == "policy_inference_failed"
    assert session.process(*pair(7, epoch=1))["history_reset_reason"] == "policy_inference_failed"
    for obs in diagnostic_policy.calls:
        np.testing.assert_array_equal(obs[18:36], obs[:18])


@pytest.mark.parametrize("reason", ["missing_goal", "nonfinite_goal", "robot_missing", "task_id", "task",
                                    "identity_calibrated", "invalid_transform", "missing_model"])
def test_failed_policy_setup_never_emits_an_action(diagnostic_policy, monkeypatch, reason):
    config = diagnostic_policy.config
    if reason == "missing_goal":
        del config["goal"]
    elif reason == "nonfinite_goal":
        config["goal"]["position_m"][0] = float("nan")
    elif reason == "robot_missing":
        del config["robot_state"]
    elif reason == "task_id":
        config["task_id"] = 1
    elif reason == "task":
        config["task"] = "panda-push-v3"
    elif reason == "identity_calibrated":
        config["calibration"]["status"] = "calibrated"
    elif reason == "invalid_transform":
        config["calibration"]["T_base_camera"][0][0] = 2
    else:
        def missing(_path, **_kwargs):
            raise FileNotFoundError("missing model.npz")
        monkeypatch.setattr(inference, "CubePolicy", missing)
    diagnostic_policy.path.write_text(yaml.safe_dump(config))
    session = PolicySession(diagnostic_policy.path, live=False)
    record = session.process(*pair())
    assert session.setup_error and record["failure_code"] == "policy_setup"
    assert not record["policy_loaded"] and record["action"] is None and not diagnostic_policy.calls


def test_stale_mismatched_and_nonfinite_observations_do_not_reach_actor(diagnostic_policy, monkeypatch):
    session = PolicySession(diagnostic_policy.path, live=True)
    monkeypatch.setattr(inference.time, "monotonic_ns", lambda: 10**9)
    frame, pose = pair()
    assert session.process(frame, pose)["failure_code"] == "stale_frame"
    assert session.process(replace(frame, acquisition_monotonic_ns=1), pose)["failure_code"] == "stale_frame"
    frame = replace(frame, acquisition_monotonic_ns=10**9)
    assert session.process(frame, replace(pose, source_frame_number=42))["failure_code"] == "frame_mismatch"
    assert session.process(frame, replace(pose, object_id="puck"))["failure_code"] == "object_mismatch"
    pose.T_frame_object[0, 3] = 1e100  # finite SE(3), overflows the training dtype
    invalid = session.process(frame, pose)
    assert invalid["failure_code"] == "invalid_observation" and invalid["observation"] is None
    pose.T_frame_object[0, 3] = np.nan  # the port also rejects mutated invalid SE(3)
    assert session.process(frame, pose)["failure_code"] == "invalid_observation"
    assert diagnostic_policy.calls == []


def test_real_checkpoint_reproduces_native_actions_and_checks_digest(tmp_path):
    if not ARTIFACT.is_dir():
        pytest.skip("export the recorded trained cube checkpoint to artifacts/ to run native parity")
    pytest.importorskip("torch")
    actor = CubePolicy(ARTIFACT)
    assert actor.metadata["source_actor_sha256"] == "bc73c8e4e9a95f61a726ee545dcdd87e88f20e784dc6e64cffb8681fa7ae5819"
    assert sha256_file(ARTIFACT / "parity.npz") == actor.metadata["parity_sha256"]
    with np.load(ARTIFACT / "parity.npz", allow_pickle=False) as fixture:
        observations, reference = fixture["observations"], fixture["native_actions"]
    actual = np.stack([actor.act(obs) for obs in observations])
    assert actual.shape == reference.shape == (64, 4)
    assert np.isfinite(actual).all() and np.max(np.abs(actual)) <= 1
    np.testing.assert_allclose(actual, reference, rtol=0, atol=PARITY_TOLERANCE)
    np.testing.assert_array_equal(actual[0], actor.act(observations[0]))
    with pytest.raises(ValueError, match="shape"):
        actor.act(observations[0, :-1])
    (tmp_path / "manifest.json").write_text(json.dumps(actor.metadata))
    (tmp_path / "model.npz").write_bytes(b"corrupted")
    with pytest.raises(ValueError, match="digest mismatch"):
        CubePolicy(tmp_path)


def test_reach_checkpoint_npz_parity_and_task_identity(tmp_path, diagnostic_policy, monkeypatch):
    if not REACH_ARTIFACT.is_dir():
        pytest.skip("export the trained Reach checkpoint to artifacts/ to run native parity")
    pytest.importorskip("torch")
    actor = CubePolicy(REACH_ARTIFACT, expected_task=REACH_TASK)
    assert actor.metadata["source_actor_sha256"] == "17039146084a4c1f931b3dcfa82f243d93393dfecc0199427b816cb5f1fe63d8"
    assert actor.metadata["environment"]["object_variant"] == "red-cube"
    assert actor.metadata["policy_hz"] == 8
    inputs = PolicyInputs.from_config(diagnostic_policy.config)
    with np.load(REACH_ARTIFACT / "parity.npz", allow_pickle=False) as fixture:
        observations = fixture["observations"]
        actual = np.stack([actor.act(obs) for obs in observations])
        np.testing.assert_allclose(actual, fixture["native_actions"], rtol=0, atol=PARITY_TOLERANCE)
        for native in observations[:actor.metadata["parity"]["reach_bank_samples"], :18]:
            pose = np.eye(4)
            pose[:3, :3] = rotation_matrix_xyzw(native[7:11])
            pose[:3, 3] = native[4:7]
            np.testing.assert_allclose(inputs.current(pose, native[:3], native[3]), native, rtol=0, atol=1e-6)
    assert actual.shape == (actor.metadata["parity"]["samples"], 4) and np.max(np.abs(actual)) <= 1
    with pytest.raises(ValueError, match="does not match artifact task"):
        CubePolicy(REACH_ARTIFACT, expected_task=PUSH_TASK)
    if ARTIFACT.is_dir():
        with pytest.raises(ValueError, match="does not match artifact task"):
            CubePolicy(ARTIFACT, expected_task=REACH_TASK)
    monkeypatch.setattr(inference, "CubePolicy", CubePolicy)
    config = diagnostic_policy.config
    config.update(artifact=str(REACH_ARTIFACT), task=PUSH_TASK)
    diagnostic_policy.path.write_text(yaml.safe_dump(config))
    session = PolicySession(diagnostic_policy.path, live=False)
    assert session.policy is None and "does not match artifact task" in session.setup_error
    config.update(task=REACH_TASK)
    diagnostic_policy.path.write_text(yaml.safe_dump(config))
    assert PolicySession(diagnostic_policy.path, live=False).process(*pair())["action_valid"]
    for name in ("manifest.json", "model.npz"):
        shutil.copyfile(REACH_ARTIFACT / name, tmp_path / name)
    (tmp_path / "parity.npz").write_bytes(b"corrupted")
    with pytest.raises(ValueError, match="parity digest mismatch"):
        CubePolicy(tmp_path)
    manifest = actor.metadata
    manifest["environment"]["action_scale"] = 0.005
    (tmp_path / "manifest.json").write_text(json.dumps(manifest))
    with pytest.raises(ValueError, match="disagrees with its source contract"):
        CubePolicy(tmp_path)


def test_reach_decisions_use_previous_decision_and_reset_on_tracking_loss(diagnostic_policy):
    config = diagnostic_policy.config
    config["task"] = REACH_TASK
    config["goal"]["position_m"] = [0.05, 0.60, 0.20]
    diagnostic_policy.path.write_text(yaml.safe_dump(config))
    session = PolicySession(diagnostic_policy.path, live=False)

    def process(number, ms, status=TrackingStatus.TRACKED):
        frame, pose = pair(number, x=number / 100, status=status)
        stamp = ms * 1_000_000
        return session.process(replace(frame, timestamp_ns=stamp), replace(pose, timestamp_ns=stamp))

    assert process(1, 0)["task_success"]  # Exactly 50 mm in the policy observation.
    skipped = process(2, 60)
    assert skipped["decision_skipped"] and skipped["action"] is None and skipped["failure_code"] is None
    second = process(3, 125)
    assert second["action_valid"] and second["task"] == REACH_TASK
    at_reset, at_second = diagnostic_policy.calls
    np.testing.assert_array_equal(at_reset[:18], at_reset[18:36])
    np.testing.assert_array_equal(at_second[18:36], at_reset[:18])
    np.testing.assert_array_equal(at_second[11:18], np.zeros(7))
    np.testing.assert_allclose(at_second[36:39], config["goal"]["position_m"])
    assert not np.array_equal(at_second[4:7], at_second[36:39])
    assert process(4, 150, TrackingStatus.TRACKING_FAILED)["failure_code"] == "invalid_pose"
    assert process(5, 200)["decision_skipped"]
    assert process(6, 250)["history_reset_reason"] == "invalid_pose"
    np.testing.assert_array_equal(diagnostic_policy.calls[-1][:18], diagnostic_policy.calls[-1][18:36])
    reregistered = process(7, 300, TrackingStatus.REREGISTERED)
    assert reregistered["failure_code"] == "policy_history_reset"
    assert process(8, 375)["history_reset_reason"] == "reregistered"
    config["goal"]["position_m"][0] += 0.00001
    diagnostic_policy.path.write_text(yaml.safe_dump(config))
    assert not PolicySession(diagnostic_policy.path, live=False).process(*pair())["task_success"]


def test_replay_cli_reads_recorded_frames_and_logs_actions(tmp_path, monkeypatch, diagnostic_policy):
    episode = tmp_path / "episode"
    rgb, depth = episode / "rgb", episode / "depth"
    rgb.mkdir(parents=True)
    depth.mkdir()
    (episode / "camera.json").write_text(json.dumps({"K": np.eye(3).tolist(), "depth_scale": 0.001,
                                                      "timestamps_ns": {"000001": 100, "000002": 200}}))
    for number in (1, 2):
        name = f"{number:06d}.png"
        assert cv2.imwrite(str(rgb / name), np.zeros((10, 10, 3), dtype=np.uint8))
        assert cv2.imwrite(str(depth / name), np.full((10, 10), 1000, dtype=np.uint16))
    pipeline = SimpleNamespace(
        last_diagnostics={"state": "tracking"},
        process_frame=lambda frame: pair(frame.frame_number, status=(
            TrackingStatus.REGISTERED if frame.frame_number == 1 else TrackingStatus.DETECTION_FAILED))[1],
    )
    monkeypatch.setattr(replay_perception, "build_pipeline", lambda *_, **_kw: pipeline)
    output = tmp_path / "result"
    args = ["--input", str(episode), "--output", str(output), "--policy-config", str(diagnostic_policy.path),
            "--config", str(ROOT / "configs" / "legacy" / "perception.yaml")]
    assert replay_perception.main(args) == 0
    records = [json.loads(line) for line in (output / "policy_results.jsonl").read_text().splitlines()]
    assert len(records) == 2 and records[0]["timestamp_ns"] == 100
    assert len(records[0]["policy"]["observation"]) == 39
    assert records[0]["policy"]["action"] == ACTION.tolist()
    assert records[1]["policy"]["action"] is None
    metrics = json.loads((output / "metrics.json").read_text())
    assert metrics["policy"]["valid_actions"] == 1
    assert metrics["policy"]["execution_mode"] == "inference_only"
    assert (output / "poses.npy").is_file() and (output / "poses.csv").is_file()
    assert replay_perception.main(args) == 1

    monkeypatch.setattr(inference, "CubePolicy", CubePolicy)
    failed = tmp_path / "failed"
    args[args.index(str(output))] = str(failed)
    assert replay_perception.main(args) == 1
    metadata = json.loads((failed / "metrics.json").read_text())["policy"]
    assert not metadata["policy_loaded"] and metadata["setup_error"]


def robot_config(test_policy, *, reference="ee_proxy"):
    ipc = test_policy.path.parent / "robot-ipc"
    ipc.mkdir(mode=0o700)
    test_policy.config["robot_state"] = {
        "source": "ros1", "frame": "robot_base", "frame_validation_status": "unverified",
        "ipc_directory": "robot-ipc", "max_age_s": 0.20, "max_receive_skew_s": 0.05,
        "tcp_reference": reference,
    }
    test_policy.path.write_text(yaml.safe_dump(test_policy.config))
    return ipc


def test_ros_policy_gates_receive_age_skew_invalid_width_and_reader_restart(diagnostic_policy, monkeypatch):
    from panda_deployment.robot_state import LatestStateWriter

    ipc = robot_config(diagnostic_policy)
    diagnostic_policy.config["robot_state"]["tcp_offset_ee_m"] = [0.0, 0.0, -0.099]
    diagnostic_policy.path.write_text(yaml.safe_dump(diagnostic_policy.config))
    session = PolicySession(diagnostic_policy.path, live=True)
    clock = [1_000_000_000]
    monkeypatch.setattr(inference.time, "monotonic_ns", lambda: clock[0])
    raw = [0.42, -0.03, 0.31, 0, 0, 1.25, 0.07]

    def process(number, *, camera_age_ms=10, status=TrackingStatus.TRACKED):
        frame, pose = pair(number, status=status)
        frame = replace(frame, acquisition_monotonic_ns=clock[0] - camera_age_ms * 10**6)
        return session.process(frame, pose)

    assert process(1)["failure_code"] == "robot_state_unavailable"
    with LatestStateWriter(ipc) as writer:
        assert process(2)["robot_state"]["connection"] == "waiting"
        writer.receive(raw)
        clock[0] += 5_000_000
        first = process(3)
        assert first["action_valid"] and len(first["observation"]) == 39
        state = first["robot_state"]
        assert state["raw_pose7"] == raw and state["robot_state_age_ms"] == 5
        assert state["state_perception_receive_skew_ms"] == 5
        assert state["robot_state_receive_monotonic_ns"] == 1_000_000_000
        assert state["perception_receive_monotonic_ns"] == 995_000_000
        assert state["tcp_validation_status"] == state["frame_validation_status"] == "unverified"
        assert state["tcp_reference"] == "ee_proxy" and state["tcp_offset_ee_m"] is None
        assert state["gripper_width_source"] == "controller_reported_estimate"
        np.testing.assert_allclose(first["observation"][:4], [0.03, 0.58, 0.31, 0.07 / 0.085])
        np.testing.assert_array_equal(first["observation"][:18], first["observation"][18:36])
        raw[0] = 0.48
        writer.receive(raw)
        second = process(4)
        np.testing.assert_array_equal(second["observation"][18:36], first["observation"][:18])
        skew = process(5, camera_age_ms=60)
        assert skew["failure_code"] == "robot_state_skew" and skew["action"] is None
        clock[0] += 201_000_000
        stale = process(6)
        assert stale["failure_code"] == "robot_state_stale" and stale["action"] is None
        assert stale["robot_state"]["connection"] == "stale"
        writer.receive([*raw[:6], -0.005])
        invalid = process(7)
        assert invalid["failure_code"] == "robot_state_invalid" and invalid["action"] is None
        assert invalid["robot_state"]["gripper_width_m"] == -0.005
        writer.receive(raw)
        recovered = process(8)
        np.testing.assert_array_equal(recovered["observation"][:18], recovered["observation"][18:36])
        first_session = recovered["robot_state"]["reader_session_id"]
        writer.mark_disconnected()
        assert process(9)["robot_state"]["connection"] == "disconnected"
        writer.receive(raw)
        assert process(10)["history_reset_reason"] == "robot_state_unavailable"
    with LatestStateWriter(ipc) as writer:
        writer.receive(raw)
        restarted = process(11)
        assert restarted["robot_state"]["reader_session_id"] != first_session
        assert restarted["history_reset_reason"] == "robot_state_reader_restarted"
        np.testing.assert_array_equal(restarted["observation"][:18], restarted["observation"][18:36])
        lost = process(12, status=TrackingStatus.TRACKING_FAILED)
        assert lost["robot_state"]["status"] == "ok" and lost["action"] is None
    stopped = process(13)
    assert stopped["robot_state"]["connection"] == "stopped" and stopped["action"] is None
    metrics = session.metadata()
    assert metrics["valid_actions"] == 5 and metrics["valid_action_ratio"] == pytest.approx(5 / 13)
    ros = metrics["ros_state"]
    assert ros["received_messages"] == 6 and ros["invalid_messages"] == 1
    assert ros["valid_state_frames"] == 6 and ros["invalid_state_frames"] == 7
    assert ros["reader_disconnects"] == 4 and ros["reader_reconnects"] == 3
    assert ros["policy_stale_rejections"] == 1
    assert ros["state_age_ms"]["max"] == pytest.approx(201)
    assert len(ros["reader_sessions"]) == 2


def test_hardware_telemetry_remains_read_only_and_missing_width_blocks_action(diagnostic_policy):
    import time

    from panda_deployment.control_protocol import HARDWARE_STATE_TOPIC, RobotMeasurement, RobotState, encode
    from panda_deployment.robot_state import LatestStateWriter, read_snapshot

    ipc = robot_config(diagnostic_policy)
    diagnostic_policy.config["robot_state"].update(topic=HARDWARE_STATE_TOPIC, tcp_offset_ee_m=[0.0, 0.0, -0.099])
    diagnostic_policy.path.write_text(yaml.safe_dump(diagnostic_policy.config))
    session = PolicySession(diagnostic_policy.path, live=True)
    q = float(np.sqrt(0.5))
    measured = RobotMeasurement(1, (0.25, 0.125, 0.5), (q, 0, 0, q), (0,) * 7, (0,) * 7,
                                (0,) * 6, None, robot_mode="Idle", commanded_ee_quaternion_base_xyzw=(0, 0, 0, 1))
    state = RobotState("controller-a", 2, 1, "disarmed", True, measured)
    with LatestStateWriter(ipc, topic=HARDWARE_STATE_TOPIC) as writer:
        writer.receive(encode(state))
        frame, pose = pair()
        result = session.process(replace(frame, acquisition_monotonic_ns=time.monotonic_ns()), pose)
        assert result["execution_mode"] == "inference_only" and result["action"] is None
        assert result["failure_code"] == "robot_gripper_unavailable" and not diagnostic_policy.calls
        robot = result["robot_state"]
        assert robot["ee_position_base_m"] == [0.25, 0.125, 0.5] and robot["controller_status"] == "disarmed"
        assert robot["tcp_position_base_m"] == pytest.approx([0.25, 0.224, 0.5])
        assert robot["tcp_world_m"] == pytest.approx([-0.224, 0.41, 0.5])
        assert robot["tcp_reference"] == "ee_offset" and robot["tcp_validation_status"] == "unverified"
        assert robot["tcp_offset_source"] == "historical_estimate" and robot["tcp_offset_ee_m"] == (0.0, 0.0, -0.099)
        assert robot["gripper_width_m"] is None and robot["raw_pose7"] is None

        writer.receive(encode(replace(state, sequence=1)))
        assert "out-of-order" in read_snapshot(ipc)["message_error"]
        writer.receive(encode(replace(state, session_id="controller-b", sequence=1)))
        switched = read_snapshot(ipc)
        assert switched["continuity"] == 2 and switched["controller_state"]["session_id"] == "controller-b"
        writer.receive(encode(replace(state, sequence=3)))
        assert "retired" in read_snapshot(ipc)["message_error"]

        with_width = replace(measured, gripper_width_m=0.08, ee_quaternion_base_xyzw=(0, q, 0, q))
        writer.receive(encode(replace(state, session_id="controller-b", sequence=2, measurement=with_width)))
        frame, pose = pair(2)
        valid = session.process(replace(frame, acquisition_monotonic_ns=time.monotonic_ns()), pose)
        assert valid["execution_mode"] == "inference_only" and valid["action"] == ACTION.tolist()
        assert valid["observation_valid"] and len(valid["observation"]) == 39
        assert valid["robot_state"]["tcp_position_base_m"] == pytest.approx([0.151, 0.125, 0.5])
        assert valid["observation"][:3] == pytest.approx([-0.125, 0.311, 0.5])
        assert valid["observation"][18:21] == valid["observation"][:3]
        assert valid["observation"][3] == pytest.approx(0.08 / 0.085)
        assert valid["robot_state"]["gripper_width_source"] == "robotiq_encoder_estimate"

        writer.receive(encode(replace(state, session_id="controller-b", sequence=3)))
        frame, pose = pair(3)
        expired = session.process(replace(frame, acquisition_monotonic_ns=time.monotonic_ns()), pose)
        assert expired["failure_code"] == "robot_gripper_unavailable" and expired["action"] is None
        assert len(diagnostic_policy.calls) == 1

    settings = session.metadata()["inputs"]["robot_state"]
    assert settings["tcp_offset_source"] == "historical_estimate" and settings["tcp_validation_status"] == "unverified"


@pytest.mark.parametrize("observe_reset", [False, True])
def test_reset_session_clears_live_observation_history(diagnostic_policy, monkeypatch, observe_reset):
    from panda_deployment.control_protocol import HARDWARE_STATE_TOPIC, RobotMeasurement, RobotState, encode
    from panda_deployment.robot_state import LatestStateWriter

    ipc = robot_config(diagnostic_policy)
    diagnostic_policy.config["task"] = REACH_TASK
    diagnostic_policy.config["robot_state"].update(topic=HARDWARE_STATE_TOPIC, tcp_offset_ee_m=[0.0, 0.0, -0.099])
    diagnostic_policy.path.write_text(yaml.safe_dump(diagnostic_policy.config))
    session = PolicySession(diagnostic_policy.path, live=True)
    clock = [1_000_000_000]
    monkeypatch.setattr(inference.time, "monotonic_ns", lambda: clock[0])

    with LatestStateWriter(ipc, topic=HARDWARE_STATE_TOPIC) as writer:
        def process(number, session_id, status):
            clock[0] += 125_000_000
            measured = RobotMeasurement(clock[0], (0.25 + 0.01 * number, 0.125, 0.5), (0, 0, 0, 1),
                                        (0,) * 7, (0,) * 7, (0,) * 6, 0.06, robot_mode="Idle")
            writer.receive(encode(RobotState(session_id, number, clock[0], status, True, measured)))
            frame, pose = pair(number, x=number / 100)
            return session.process(replace(frame, acquisition_monotonic_ns=clock[0]), pose)

        before = process(1, "before-reset", "moving")
        moving = process(2, "before-reset", "moving")
        assert moving["observation"][18:36] == before["observation"][:18]
        if observe_reset:
            assert process(3, "after-reset", "stopped")["action"] is None
        reset = process(4, "after-reset", "disarmed")
        assert reset["action_valid"]
        assert reset["observation"][:18] == reset["observation"][18:36]
        assert reset["history_reset_reason"] == ("robot_state_invalid" if observe_reset else "robot_state_continuity_changed")


@pytest.mark.parametrize("offset", [[0, 0], [0, 0, float("nan")], [False, 0, -0.099]])
def test_hardware_rejects_malformed_ee_to_tcp_offset(diagnostic_policy, offset):
    from panda_deployment.control_protocol import HARDWARE_STATE_TOPIC

    robot_config(diagnostic_policy)
    diagnostic_policy.config["robot_state"].update(topic=HARDWARE_STATE_TOPIC, tcp_offset_ee_m=offset)
    diagnostic_policy.path.write_text(yaml.safe_dump(diagnostic_policy.config))
    session = PolicySession(diagnostic_policy.path, live=True)
    assert "tcp_offset_ee_m" in session.setup_error and session.policy is None


def test_ros_state_proxy_requires_opt_in_and_is_rejected_for_replay(diagnostic_policy):
    import time

    from panda_deployment.robot_state import LatestStateWriter

    ipc = robot_config(diagnostic_policy, reference="unavailable")
    del diagnostic_policy.config["robot_state"]["tcp_reference"]
    diagnostic_policy.path.write_text(yaml.safe_dump(diagnostic_policy.config))
    with LatestStateWriter(ipc) as writer:
        writer.receive([0.45, 0, 0.36, 0, 0, 1.57, 0.08])
        live = PolicySession(diagnostic_policy.path, live=True)
        frame, pose = pair()
        result = live.process(replace(frame, acquisition_monotonic_ns=time.monotonic_ns()), pose)
        assert result["failure_code"] == "robot_tcp_unverified" and result["action"] is None
        assert result["robot_state"]["raw_pose7"][:3] == [0.45, 0, 0.36]
        assert result["robot_state"]["gripper_opening_ratio"] == pytest.approx(0.08 / 0.085)
        assert result["robot_state"]["tcp_world_m"] is None
        replay = PolicySession(diagnostic_policy.path, live=False)
        assert "live only" in replay.setup_error and replay.policy is None
        assert not diagnostic_policy.calls
    del diagnostic_policy.config["robot_state"]["frame_validation_status"]
    diagnostic_policy.path.write_text(yaml.safe_dump(diagnostic_policy.config))
    assert PolicySession(diagnostic_policy.path, live=True).setup_error


def test_ros_state_real_checkpoint_produces_repeatable_action(tmp_path):
    import time

    from panda_deployment.robot_state import LatestStateWriter

    if not ARTIFACT.is_dir():
        pytest.skip("trained deployment artifact unavailable")
    pytest.importorskip("torch")
    config = yaml.safe_load((ROOT / "configs" / "policy_push_cube_ros_smoke.yaml").read_text())
    config.update(artifact=str(ARTIFACT))
    config["robot_state"]["ipc_directory"] = str(tmp_path)
    config_path = tmp_path / "policy.yaml"
    config_path.write_text(yaml.safe_dump(config))
    session = PolicySession(config_path, live=True)
    assert session.setup_error is None
    with LatestStateWriter(tmp_path) as writer:
        writer.receive([0.42, -0.03, 0.31, 0, 0, 1.25, 0.07])
        frame, pose = pair()
        frame = replace(frame, acquisition_monotonic_ns=time.monotonic_ns())
        record = session.process(frame, pose)
        assert record["action_valid"] and np.asarray(record["action"]).shape == (4,)
        assert np.isfinite(record["action"]).all() and np.max(np.abs(record["action"])) <= 1
        observation = np.asarray(record["observation"], dtype=np.float32)
        assert record["action"] == session.policy.act(observation).tolist()


def test_lab_reach_reports_geometric_success_on_decisions(diagnostic_policy):
    config = diagnostic_policy.config
    config["task"] = LAB_REACH_TASK
    config["robot_state"]["gripper_opening_ratio"] = 0
    config["goal"]["position_m"] = config["robot_state"]["tcp_m"]
    config["calibration"]["T_policy_world_base"] = [[0,-1,0,0],[1,0,0,.16],[0,0,1,0],[0,0,0,1]]
    diagnostic_policy.path.write_text(yaml.safe_dump(config))
    session = PolicySession(diagnostic_policy.path, live=False)
    assert session.setup_error is None
    for i, count in enumerate([1, 2, 1, 2, 3]):
        frame, pose = pair(i, epoch=int(i >= 2))
        stamp = i * 125_000_000
        result = session.process(replace(frame, timestamp_ns=stamp), replace(pose, timestamp_ns=stamp))
        assert result["success_streak"] == count
        assert result["task_success"] is (count == 3)


def test_lab_reach_horizon_and_post_stop_feedback(diagnostic_policy, monkeypatch):
    from types import SimpleNamespace
    config = diagnostic_policy.config
    config["task"] = LAB_REACH_TASK
    config["robot_state"]["gripper_opening_ratio"] = 0
    tcp = config["robot_state"]["tcp_m"]
    config["goal"]["position_m"] = tcp
    config["calibration"]["T_policy_world_base"] = [[0,-1,0,0],[1,0,0,.16],[0,0,1,0],[0,0,0,1]]
    diagnostic_policy.path.write_text(yaml.safe_dump(config))
    session = PolicySession(diagnostic_policy.path, live=False)
    for i in range(201):
        frame, pose = pair(i)
        stamp = i * 125_000_000
        row = session.process(replace(frame, timestamp_ns=stamp), replace(pose, timestamp_ns=stamp))
        assert row["action_valid"] is (i < 200)
    assert row["status"] == "horizon" and row["success_steps"] == 200
    assert row["first_success_step"] == 1 and row["final_success"]
    assert len(diagnostic_policy.calls) == 200

    session = PolicySession(diagnostic_policy.path, live=False)
    session.live = True
    state = dict(controller_session_id="a", task_start_sequence=3, gripper_opening_ratio=0.,
                 tcp_world_m=tcp, failure_code=None)
    session.ros_state = SimpleNamespace(sample=lambda stamp: (state, None))
    for i, (status, step) in enumerate([("armed", 0), ("moving", 1), ("moving", 1),
                                        ("moving", 200), ("disarmed", 200), ("disarmed", 200)]):
        stamp = (i+1) * 125_000_000
        monkeypatch.setattr(inference.time, "monotonic_ns", lambda: stamp+10)
        state.update(controller_status=status, task_steps=step, robot_state_receive_monotonic_ns=stamp+1)
        if step == 200:
            state["tcp_world_m"] = [tcp[0]+.1, *tcp[1:]]
        frame, pose = pair(i)
        row = session.process(replace(frame, acquisition_monotonic_ns=stamp), pose)
        assert row["failure_code"] is None
        assert row["action_valid"] is (step < 200)
    assert row["episode_success"] and row["final_success"] is False
    assert row["observed_steps"] == 2 and row["success_steps"] == 1
