import numpy as np
import pytest

from panda_deployment.perception.kalman import KalmanSettings, PositionKalmanFilter


def ns(seconds):
    return round(seconds * 1e9)


def test_white_acceleration_propagation_with_full_covariances():
    D = np.array([[0.2, 0.1, 0], [0.1, 0.2, 0], [0, 0, 0.3]])
    filter_ = PositionKalmanFilter(KalmanSettings(acceleration_spectral_density_m2_s3=D))
    initial = filter_.update([0.3, 0.4, 0.8], 7)
    dt = 0.123
    F = np.eye(6)
    F[:3, 3:] = dt * np.eye(3)
    Q = np.block([[dt**3 / 3 * D, dt**2 / 2 * D], [dt**2 / 2 * D, dt * D]])
    estimate = filter_.predict(7 + ns(dt))
    np.testing.assert_allclose(estimate.covariance, F @ initial.covariance @ F.T + Q)
    np.testing.assert_array_equal(estimate.position_m, initial.position_m)
    assert estimate.source == "prediction" and estimate.consecutive_misses == 1
    assert estimate.measurement_age_s == pytest.approx(dt)


def test_accepts_rank_deficient_process_noise_and_position_prior():
    diagonal = np.ones(3)
    covariance = np.outer(diagonal, diagonal)
    filter_ = PositionKalmanFilter(KalmanSettings(
        acceleration_spectral_density_m2_s3=covariance, initial_position_covariance_m2=covariance,
        max_position_std_m=10,
    ))
    assert filter_.update([0.3, 0.4, 0.8], 0).trusted
    result = filter_.update([0.3, 0.4, 0.8], ns(0.1))
    assert result.trusted and np.linalg.eigvalsh(result.covariance)[0] >= -1e-14


def test_joseph_update_and_innovation_against_reference():
    R = np.array([[0.004, 0.001, 0], [0.001, 0.004, 0], [0, 0, 0.002]])
    settings = KalmanSettings(measurement_covariance_m2=R, innovation_gating=False)
    filter_, predictor = PositionKalmanFilter(settings), PositionKalmanFilter(settings)
    for model in (filter_, predictor):
        model.update([0.1, 0.2, 0.3], 0)
    prior = predictor.predict(ns(0.17))
    z = np.array([0.11, 0.16, 0.34])
    innovation = z - prior.position_m
    H = np.eye(6)[:3]
    P = prior.covariance
    S = H @ P @ H.T + R
    K = np.linalg.solve(S, H @ P).T
    A = np.eye(6) - K @ H
    result = filter_.update(z, ns(0.17))
    np.testing.assert_allclose(result.innovation_m, innovation)
    assert result.mahalanobis_squared == pytest.approx(innovation @ np.linalg.solve(S, innovation))
    np.testing.assert_allclose(np.r_[result.position_m, result.velocity_m_s], np.r_[prior.position_m, prior.velocity_m_s] + K @ innovation)
    np.testing.assert_allclose(result.covariance, A @ P @ A.T + K @ R @ K.T)


@pytest.mark.parametrize("velocity", ([0., 0., 0.], [0.040, -0.02, 0.01]))
def test_irregular_sampling_learns_position_velocity_and_reduces_noise(velocity):
    rng = np.random.default_rng(128)
    filter_ = PositionKalmanFilter(KalmanSettings(
        acceleration_spectral_density_m2_s3=(0.001, 0.001, 0.001), innovation_gating=False,
    ))
    stamps = np.cumsum(rng.uniform(0.02, 0.075, size=300))
    truth = [0.05, 0.1, 0.9] + stamps[:, None] * velocity
    noisy = truth + rng.normal(0, 0.005, size=truth.shape)
    results = [filter_.update(measurement, ns(stamp)) for measurement, stamp in zip(noisy, stamps)]
    filtered = np.stack([result.position_m for result in results])
    assert np.mean((filtered[30:] - truth[30:]) ** 2) < 0.55 * np.mean((noisy[30:] - truth[30:]) ** 2)
    assert np.linalg.norm(np.mean([r.velocity_m_s for r in results[200:]], axis=0) - velocity) < 0.005
    for result in results:
        np.testing.assert_array_equal(result.covariance, result.covariance.T)
        assert np.linalg.eigvalsh(result.covariance).min() >= -1e-14


def test_acceleration_deceleration_and_stop():
    filter_ = PositionKalmanFilter(KalmanSettings(innovation_gating=False))
    times = np.arange(90) / 25
    position = np.where(times < 0.8, 0, 0.10 * np.clip(times - 0.8, 0, 1.0) ** 2)
    position += 0.2 * np.clip(times - 1.8, 0, 0.5) - 0.2 * np.clip(times - 1.8, 0, 0.5) ** 2
    estimates = [filter_.update([p, 0, 0.8], ns(t)) for t, p in zip(times, position)]
    assert estimates[40].velocity_m_s[0] > 0.10
    assert abs(estimates[-1].velocity_m_s[0]) < 0.003
    assert abs(estimates[-1].position_m[0] - position[-1]) < 0.003


def test_missing_timeout_and_registration_bypass_while_tracked_outlier_is_rejected():
    filter_ = PositionKalmanFilter(KalmanSettings(max_prediction_age_s=0.15, max_position_std_m=0.2))
    missing = filter_.predict(0)
    assert missing.position_m is None and missing.trust_reason == "uninitialized"
    first = filter_.update([0, 0, 0.8], ns(0.02))
    assert first.trusted and first.consecutive_misses == 0
    rejected = filter_.update([0.2, 0, 0.8], ns(0.06))
    assert rejected.measurement_status == "gate_rejected" and rejected.reason == "innovation_gate"
    assert rejected.mahalanobis_squared > 11.34 and rejected.consecutive_misses == 1
    np.testing.assert_array_equal(rejected.position_m, first.position_m)
    assert filter_.predict(ns(0.10)).trusted
    expired = filter_.predict(ns(0.25))
    assert expired.position_m is not None and not expired.trusted and expired.consecutive_misses == 3
    assert expired.trust_reason == "prediction_age_exceeded"
    recovered = filter_.update([0.5, 0, 0.8], ns(0.26), reinitialize=True)
    assert recovered.trusted and recovered.reset_reason == "registration" and recovered.consecutive_misses == 0
    np.testing.assert_array_equal(recovered.position_m, [0.5, 0, 0.8])
    np.testing.assert_array_equal(recovered.velocity_m_s, np.zeros(3))
    np.testing.assert_array_equal(recovered.covariance, first.covariance)


def test_uncertainty_limit_and_gap_discard_state_without_losing_measurement_age():
    filter_ = PositionKalmanFilter(KalmanSettings(max_position_std_m=0.015, max_dt_s=0.5))
    first = filter_.update([0, 0, 0.8], 0)
    assert first.trusted
    uncertain = filter_.predict(ns(0.15))
    assert not uncertain.trusted and uncertain.trust_reason == "position_uncertainty_exceeded"
    assert uncertain.position_std_m > first.position_std_m
    gap = filter_.predict(ns(0.8))
    assert gap.position_m is None and gap.reset_reason == "time_gap" and gap.consecutive_misses == 2
    assert gap.measurement_age_s == pytest.approx(0.8)
    recovered = filter_.update([4, 0, 0], ns(0.81))
    assert recovered.trusted and recovered.consecutive_misses == 0
    assert filter_.update([9, 0, 0], ns(2.0)).reset_reason == "time_gap"


def test_invalid_timestamps_and_positions_have_distinct_status_and_no_time_rewind():
    filter_ = PositionKalmanFilter(KalmanSettings(innovation_gating=False))
    filter_.update([0, 0, 0.8], ns(1))
    for stamp, reason in [(None, "missing_timestamp"), (np.nan, "invalid_timestamp"),
                          (np.inf, "invalid_timestamp"), (True, "invalid_timestamp"),
                          (ns(1), "duplicate_timestamp"), (ns(0.9), "timestamp_reversed")]:
        estimate = filter_.update([9, 0, 0], stamp, reinitialize=True)
        assert estimate.reason == reason and estimate.position_m is None
        assert estimate.last_measurement_timestamp_ns == ns(1)
    for i, bad in enumerate(([np.nan, 0, 0], [np.inf, 0, 0], [1, 2], ["1", "2", "3"]), start=1):
        estimate = filter_.update(bad, ns(1 + i * 0.01))
        assert estimate.measurement_status == "invalid" and estimate.consecutive_misses == i
        np.testing.assert_array_equal(estimate.position_m, [0, 0, 0.8])
    accepted = filter_.update([0.3, 0, 0.8], ns(1.05))
    assert accepted.measurement_status == "accepted" and accepted.mahalanobis_squared > 11.34
    accepted.position_m[:] = 99
    accepted.covariance[:] = 99
    estimate = filter_.predict(ns(1.06))
    assert estimate.position_m.max() < 1 and estimate.covariance.max() < 1
    filter_.reset()
    assert filter_.update([0, 0, 0.8], 0).trusted


@pytest.mark.parametrize("values", [
    {"measurement_covariance_m2": [0, 1, 1]},
    {"initial_position_covariance_m2": [1, np.nan, 1]},
    {"initial_velocity_covariance_m2_s2": [-1, 1, 1]},
    {"measurement_covariance_m2": [[1, 0.2, 0], [0, 1, 0], [0, 0, 1]]},
    {"acceleration_spectral_density_m2_s3": [[1, 2, 0], [2, 1, 0], [0, 0, 1]]},
    {"innovation_gating": "false"}, {"mahalanobis_squared_threshold": 0},
    {"max_prediction_age_s": 0}, {"max_position_std_m": -1}, {"max_dt_s": np.inf},
])
def test_rejects_illegal_filter_settings(values):
    with pytest.raises(ValueError):
        KalmanSettings(**values)
