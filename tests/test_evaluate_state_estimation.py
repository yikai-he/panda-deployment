import json

import pytest

from scripts import evaluate_state_estimation as evaluation


def test_synthetic_experiment_compares_same_faults_without_overwriting(tmp_path):
    output = tmp_path / "experiment"
    command = ["--synthetic", "--output", str(output), "--scenario", "mixed", "--seed", "2026"]
    assert evaluation.main(command) == 0
    metrics_path = output / "metrics.json"
    first = metrics_path.read_bytes()
    metrics = json.loads(first)
    assert set(metrics["methods"]) == set(evaluation.METHODS)
    assert metrics["ground_truth"] == "synthetic"
    assert set(metrics["fault_counts"]) == {
        "random_dropout", "simulated_occlusion", "gaussian_noise", "translation_outlier",
        "drift", "registration_jump",
    }
    results = metrics["methods"]
    assert results["raw"]["missing_translation_error_vs_ground_truth"] is None
    assert results["kalman_gated"]["missing_estimate_availability"] > 0
    assert results["kalman_gated"]["outlier_rejection_rate"] > results["kalman"]["outlier_rejection_rate"]
    assert results["kalman_gated"]["prediction_position_std_m"]["max"] > 0
    trajectory = [json.loads(line) for line in (output / "trajectory.jsonl").read_text().splitlines()]
    assert len(trajectory) == metrics["frames"]
    assert any(r["measurement_m"] is None and r["ground_truth_m"] is not None for r in trajectory)
    assert any(b["frame_number"] - a["frame_number"] > 1 for a, b in zip(trajectory, trajectory[1:]))
    with pytest.raises(SystemExit) as exc:
        evaluation.main(command)
    assert exc.value.code == 2 and metrics_path.read_bytes() == first


def test_recorded_pose_metrics_do_not_use_raw_as_ground_truth(tmp_path):
    source = tmp_path / "poses.csv"
    source.write_text(
        "frame_id,frame_number,timestamp_ns,object_id,valid,status,T03,T13,T23\n"
        "camera,0,1000000000,red_cube,True,registered,0.1,0,0.8\n"
        "camera,1,1040000000,red_cube,False,tracking_failed,nan,nan,nan\n"
        "camera,2,1110000000,red_cube,True,reregistered,0.12,0,0.8\n"
    )
    output = tmp_path / "observed"
    assert evaluation.main(["--input", str(source), "--assume-static", "--output", str(output)]) == 0
    observed = json.loads((output / "metrics.json").read_text())
    assert observed["ground_truth"] is None
    assert observed["methods"]["kalman"]["translation_error_vs_ground_truth"] is None
    assert observed["methods"]["kalman"]["missing_translation_error_vs_ground_truth"] is None
    assert observed["methods"]["kalman"]["difference_from_unperturbed_raw_m"]["samples"] == 2
    assert observed["methods"]["kalman"]["recovery_after_measurements_resume_s"]["mean"] == 0
    assert observed["methods"]["kalman"]["blackout_to_measurement_recovery_s"]["mean"] == pytest.approx(0.07)

    truth = tmp_path / "independent.csv"
    truth.write_text("frame_id,stream_epoch,frame_number,x_m,y_m,z_m\ncamera,0,0,0.1,0,0.8\n"
                     "camera,0,1,0.11,0,0.8\ncamera,0,2,0.12,0,0.8\n")
    output = tmp_path / "with_truth"
    assert evaluation.main(["--input", str(source), "--ground-truth", str(truth), "--output", str(output)]) == 0
    measured = json.loads((output / "metrics.json").read_text())
    missing = measured["methods"]["kalman"]["missing_translation_error_vs_ground_truth"]
    assert missing == {"samples": 1, "rmse_m": pytest.approx(0.01), "mae_m": pytest.approx(0.01)}
