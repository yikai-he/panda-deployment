"""NumPy position/velocity Kalman filter for one object in a fixed frame.

Each predict or update consumes a new timestamp in integer nanoseconds from
one clock. Position is in metres and velocity in metres per second. Reset at
any sequence, coordinate frame or clock boundary.
"""

from __future__ import annotations

from dataclasses import dataclass
from numbers import Integral, Real

import numpy as np
from numpy.typing import ArrayLike, NDArray


def _positive(value: float, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, Real) or not np.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be finite and positive")
    return float(value)


def _covariance(value: ArrayLike, name: str, *, definite: bool = False) -> NDArray[np.float64]:
    array = np.asarray(value)
    if array.dtype.kind not in "iuf" or array.shape not in ((3,), (3, 3)):
        raise ValueError(f"{name} must be a numeric diagonal triple or 3x3 matrix")
    matrix = array.astype(np.float64)
    if matrix.ndim == 1:
        matrix = np.diag(matrix)
    if not np.isfinite(matrix).all() or not np.allclose(matrix, matrix.T, rtol=1e-10, atol=1e-15):
        raise ValueError(f"{name} must be finite and symmetric")
    matrix = matrix * 0.5 + matrix.T * 0.5
    if definite:
        try:
            np.linalg.cholesky(matrix)
        except np.linalg.LinAlgError as exc:
            raise ValueError(f"{name} must be positive definite") from exc
    else:
        eigenvalues, vectors = np.linalg.eigh(matrix)
        tolerance = np.finfo(np.float64).eps * 8 * np.max(np.abs(matrix))
        if not np.isfinite(eigenvalues).all() or eigenvalues[0] < -tolerance:
            raise ValueError(f"{name} must be positive semidefinite")
        if eigenvalues[0] < 0:
            matrix = (vectors * np.maximum(eigenvalues, 0)) @ vectors.T
            matrix = matrix * 0.5 + matrix.T * 0.5
    matrix.setflags(write=False)
    return matrix


@dataclass(frozen=True)
class KalmanSettings:
    acceleration_spectral_density_m2_s3: ArrayLike = (0.25, 0.25, 0.25)
    measurement_covariance_m2: ArrayLike = (0.000025, 0.000025, 0.000025)
    initial_position_covariance_m2: ArrayLike = (0.000025, 0.000025, 0.000025)
    initial_velocity_covariance_m2_s2: ArrayLike = (0.04, 0.04, 0.04)
    innovation_gating: bool = True
    mahalanobis_squared_threshold: float = 11.3448667301
    max_prediction_age_s: float = 0.30
    max_position_std_m: float = 0.06
    max_dt_s: float = 1.0

    def __post_init__(self) -> None:
        for name in (
            "acceleration_spectral_density_m2_s3", "measurement_covariance_m2",
            "initial_position_covariance_m2", "initial_velocity_covariance_m2_s2",
        ):
            matrix = _covariance(getattr(self, name), name, definite=name == "measurement_covariance_m2")
            object.__setattr__(self, name, matrix)
        for name in ("mahalanobis_squared_threshold", "max_prediction_age_s", "max_position_std_m", "max_dt_s"):
            object.__setattr__(self, name, _positive(getattr(self, name), name))
        if type(self.innovation_gating) is not bool:
            raise ValueError("innovation_gating must be a boolean")


@dataclass(frozen=True)
class PositionEstimate:
    timestamp_ns: int | None
    position_m: NDArray[np.float64] | None = None
    velocity_m_s: NDArray[np.float64] | None = None
    covariance: NDArray[np.float64] | None = None
    trusted: bool = False
    source: str = "unavailable"
    measurement_status: str = "missing"
    last_measurement_timestamp_ns: int | None = None
    measurement_age_s: float | None = None
    consecutive_misses: int = 0
    position_std_m: float | None = None
    innovation_m: NDArray[np.float64] | None = None
    mahalanobis_squared: float | None = None
    reason: str | None = None
    trust_reason: str | None = None
    reset_reason: str | None = None

    def record(self) -> dict:
        result = vars(self).copy()
        for name, value in result.items():
            if isinstance(value, np.ndarray):
                result[name] = value.tolist()
        return result


class PositionKalmanFilter:
    """Constant velocity model with continuous white acceleration noise."""

    def __init__(self, settings: KalmanSettings | None = None) -> None:
        self.settings = settings or KalmanSettings()
        self._identity = np.eye(6)
        self.reset()

    def reset(self) -> None:
        self._x: NDArray[np.float64] | None = None
        self._P: NDArray[np.float64] | None = None
        self._stamp: int | None = None
        self._last_measurement: int | None = None
        self._misses = 0

    def predict(self, timestamp_ns: int | None) -> PositionEstimate:
        """Advance one frame with no measurement."""
        return self._step(timestamp_ns, None, "missing")

    def update(
        self, position_m: ArrayLike, timestamp_ns: int | None, *, reinitialize: bool = False,
    ) -> PositionEstimate:
        """Advance one frame and correct with XYZ when accepted by the gate.

        reinitialize designates a fresh registration already accepted upstream.
        It starts a new prior at that position, with zero nominal velocity.
        """
        try:
            position = np.asarray(position_m)
            if position.shape != (3,) or position.dtype.kind not in "iuf":
                raise ValueError("expected a numeric XYZ vector")
            with np.errstate(over="raise", invalid="raise"):
                position = position.astype(np.float64)
            if not np.isfinite(position).all():
                raise ValueError("expected finite XYZ in metres")
        except (ValueError, TypeError, FloatingPointError):
            return self._step(timestamp_ns, None, "invalid", reason="invalid_position")
        return self._step(timestamp_ns, position, "accepted", reinitialize=reinitialize)

    def _step(
        self, stamp: int | None, z: NDArray[np.float64] | None, status: str, *,
        reinitialize: bool = False, reason: str | None = None,
    ) -> PositionEstimate:
        if isinstance(stamp, bool) or not isinstance(stamp, Integral) or not 0 <= stamp < 2**63:
            return self._timing_rejection(None, "missing_timestamp" if stamp is None else "invalid_timestamp")
        stamp = int(stamp)
        dt = None
        if self._stamp is not None:
            delta_ns = stamp - self._stamp
            if delta_ns <= 0:
                return self._timing_rejection(stamp, "duplicate_timestamp" if delta_ns == 0 else "timestamp_reversed")
            dt = delta_ns / 1e9

        reset_reason = None
        if dt is not None and dt > self.settings.max_dt_s:
            self._x = self._P = None
            reset_reason = "time_gap"
        elif reinitialize:
            self.reset()
            reset_reason = "registration"

        innovation = None
        distance = None
        try:
            with np.errstate(over="raise", invalid="raise", divide="raise"):
                if self._x is None:
                    x = P = None
                    if z is not None:
                        x = np.concatenate((z, np.zeros(3)))
                        P = np.zeros((6, 6))
                        P[:3, :3] = self.settings.initial_position_covariance_m2
                        P[3:, 3:] = self.settings.initial_velocity_covariance_m2_s2
                else:
                    assert dt is not None
                    x, P = self._prediction(dt)
                    if z is not None:
                        innovation = z - x[:3]
                        S = P[:3, :3] + self.settings.measurement_covariance_m2
                        distance = float(innovation @ np.linalg.solve(S, innovation))
                        if self.settings.innovation_gating and distance > self.settings.mahalanobis_squared_threshold:
                            status, reason = "gate_rejected", "innovation_gate"
                        else:
                            x, P = self._correction(x, P, S, innovation)
                if P is not None:
                    P = P * 0.5 + P.T * 0.5
                    position_std = float(np.sqrt(max(np.linalg.eigvalsh(P[:3, :3])[-1], 0)))
                    if not np.isfinite(P).all() or not np.isfinite(x).all() or not np.isfinite(position_std):
                        raise FloatingPointError("nonfinite Kalman state")
        except (FloatingPointError, OverflowError, np.linalg.LinAlgError):
            self.reset()
            return PositionEstimate(stamp, measurement_status="filter_error", reason="nonfinite_or_singular_state",
                                    trust_reason="filter_error", reset_reason="filter_error")

        self._x, self._P, self._stamp = x, P, stamp
        if status == "accepted":
            self._last_measurement, self._misses = stamp, 0
        else:
            self._misses += 1
        age = None if self._last_measurement is None else (stamp - self._last_measurement) / 1e9
        details = dict(measurement_status=status, consecutive_misses=self._misses,
                       last_measurement_timestamp_ns=self._last_measurement, measurement_age_s=age,
                       reason=reason, reset_reason=reset_reason)
        if x is None:
            return PositionEstimate(stamp, trust_reason="uninitialized", **details)
        assert age is not None and P is not None
        trust_reason = None
        if age > self.settings.max_prediction_age_s:
            trust_reason = "prediction_age_exceeded"
        elif position_std > self.settings.max_position_std_m:
            trust_reason = "position_uncertainty_exceeded"
        return PositionEstimate(
            stamp, x[:3].copy(), x[3:].copy(), P.copy(), trust_reason is None,
            "measurement" if status == "accepted" else "prediction",
            position_std_m=position_std, innovation_m=innovation, mahalanobis_squared=distance,
            trust_reason=trust_reason, **details,
        )

    def _timing_rejection(self, stamp: int | None, reason: str) -> PositionEstimate:
        return PositionEstimate(
            stamp, measurement_status="timing_rejected", last_measurement_timestamp_ns=self._last_measurement,
            consecutive_misses=self._misses, reason=reason, trust_reason="invalid_timing",
        )

    def _prediction(self, dt: float) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        F = self._identity.copy()
        F[:3, 3:] = dt * np.eye(3)
        D = self.settings.acceleration_spectral_density_m2_s3
        Q = np.empty((6, 6))
        Q[:3, :3] = (dt**3 / 3) * D
        Q[:3, 3:] = Q[3:, :3] = (dt**2 / 2) * D
        Q[3:, 3:] = dt * D
        return F @ self._x, F @ self._P @ F.T + Q

    def _correction(self, x, P, S, innovation):
        K = np.linalg.solve(S, P[:3, :]).T
        residual = self._identity.copy()
        residual[:, :3] -= K
        covariance = residual @ P @ residual.T + K @ self.settings.measurement_covariance_m2 @ K.T
        return x + K @ innovation, covariance
