"""ROS snapshot validation shared by online evaluation and legacy replay."""
from __future__ import annotations

import time
from pathlib import Path

import numpy as np

from .control_protocol import finite_vector
from .perception.transforms import rotation_matrix_xyzw, transform_point
from .robot_state import HARDWARE_STATE_TOPIC, TOPIC, gripper_ratio, read_snapshot


def _position(value, name: str) -> np.ndarray:
    if np.asarray(value).dtype.kind not in "iuf":
        raise ValueError(f"{name} must be a finite XYZ vector in metres")
    with np.errstate(over="ignore"):
        xyz = np.asarray(value, dtype=np.float32)
    if xyz.shape != (3,) or not np.isfinite(xyz).all():
        raise ValueError(f"{name} must be a finite XYZ vector in metres")
    return xyz


def _positive_seconds(value, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not np.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be finite and positive")
    return float(value)


class RosPolicyState:
    """Sample the latest local ROS snapshot and evaluate its diagnostic assumptions."""

    def __init__(self, config: dict, config_dir: Path, world_from_base: np.ndarray) -> None:
        if config["frame"] != "robot_base" or config["frame_validation_status"] != "unverified":
            raise ValueError("ROS1 requires an explicit unverified robot_base frame assumption")
        self.tcp_reference = config.get("tcp_reference", "unavailable")
        if self.tcp_reference not in ("unavailable", "ee_proxy"):
            raise ValueError("ROS1 tcp_reference must be unavailable or ee_proxy")
        if not isinstance(config["ipc_directory"], str) or not config["ipc_directory"].strip():
            raise ValueError("robot_state.ipc_directory must name a private local directory")
        self.directory = (config_dir / Path(config["ipc_directory"]).expanduser()).resolve()
        self.topic = config.get("topic", TOPIC)
        if self.topic not in (TOPIC, HARDWARE_STATE_TOPIC):
            raise ValueError(f"unsupported robot state topic: {self.topic}")
        self.tcp_offset_ee_m = None
        if self.topic == HARDWARE_STATE_TOPIC and self.tcp_reference == "ee_proxy":
            offset = config.get("tcp_offset_ee_m")
            if offset is not None:
                self.tcp_offset_ee_m = finite_vector(offset, 3, "robot_state.tcp_offset_ee_m")
                self.tcp_reference = "ee_offset"
        self.tcp_offset_source = "historical_estimate" if self.tcp_offset_ee_m is not None else None
        self.gripper_source = "robotiq_encoder_estimate" if self.topic == HARDWARE_STATE_TOPIC else "controller_reported_estimate"
        self.max_age_s = _positive_seconds(config["max_age_s"], "robot_state.max_age_s")
        self.max_skew_s = _positive_seconds(config["max_receive_skew_s"], "robot_state.max_receive_skew_s")
        self.world_from_base = world_from_base
        self.sessions: dict[str, dict] = {}
        self.last_identity: tuple[str, int] | None = None
        self.was_receiving = False
        self.ever_received = False
        self.disconnects = self.reconnects = 0
        self.valid_frames = self.invalid_frames = self.stale_rejections = 0
        self.age_count = 0
        self.age_total_ms = self.age_max_ms = 0.0

    def settings(self) -> dict:
        return {"source": "ros1", "topic": self.topic, "ipc_directory": str(self.directory),
                "frame": "robot_base", "frame_validation_status": "unverified",
                "tcp_reference": self.tcp_reference, "tcp_validation_status": "unverified",
                "tcp_offset_ee_m": self.tcp_offset_ee_m, "tcp_offset_source": self.tcp_offset_source,
                "gripper_width_source": self.gripper_source,
                "max_age_s": self.max_age_s, "max_receive_skew_s": self.max_skew_s}

    def metrics(self) -> dict:
        return {
            "received_messages": sum(row["sequence"] for row in self.sessions.values()),
            "valid_messages": sum(row["valid_messages"] for row in self.sessions.values()),
            "invalid_messages": sum(row["invalid_messages"] for row in self.sessions.values()),
            "valid_state_frames": self.valid_frames, "invalid_state_frames": self.invalid_frames,
            "policy_stale_rejections": self.stale_rejections, "reader_disconnects": self.disconnects,
            "reader_reconnects": self.reconnects,
            "state_age_ms": {"samples": self.age_count,
                             "mean": self.age_total_ms / self.age_count if self.age_count else None,
                             "max": self.age_max_ms if self.age_count else None},
            "reader_sessions": self.sessions,
        }

    def sample(self, perception_ns: int | None) -> tuple[dict, str | None]:
        row = {"frame": "robot_base", "frame_validation_status": "unverified",
               "tcp_reference": self.tcp_reference, "tcp_validation_status": "unverified",
               "tcp_offset_ee_m": self.tcp_offset_ee_m, "tcp_offset_source": self.tcp_offset_source,
               "gripper_width_source": self.gripper_source,
               "status": "unavailable", "connection": "unavailable", "reader_session_id": None,
               "robot_state_sequence": None, "robot_state_receive_monotonic_ns": None,
               "perception_receive_monotonic_ns": perception_ns, "robot_state_age_ms": None,
               "state_perception_receive_skew_ms": None, "raw_pose7": None,
               "ee_position_base_m": None, "tcp_position_base_m": None, "tcp_world_m": None,
               "gripper_width_m": None, "gripper_opening_ratio": None,
               "failure_code": None, "failure_reason": None}
        reset = None
        receiving = False
        try:
            snapshot = read_snapshot(self.directory)
            if snapshot["topic"] != self.topic:
                raise ValueError(f"Reader topic mismatch: expected {self.topic}, received {snapshot['topic']}")
        except FileNotFoundError:
            row.update(failure_code="robot_state_unavailable", failure_reason="waiting for the first IPC snapshot")
        except (OSError, ValueError, OverflowError) as exc:
            row.update(status="invalid", failure_code="robot_state_invalid", failure_reason=str(exc))
        else:
            session = snapshot["session_id"]
            identity = session, snapshot["continuity"]
            if self.last_identity is not None and identity != self.last_identity:
                reset = ("robot_state_reader_restarted" if session != self.last_identity[0]
                         else "robot_state_continuity_changed")
            self.last_identity = identity
            self.sessions[session] = {key: snapshot[key] for key in (
                "sequence", "valid_messages", "invalid_messages", "receive_hz", "mean_interval_ms",
                "min_interval_ms", "max_interval_ms",
            )}
            receiving = self._evaluate(row, snapshot, perception_ns)
        restarted = reset == "robot_state_reader_restarted"
        self.disconnects += int(self.was_receiving and (not receiving or restarted))
        self.reconnects += int(receiving and self.ever_received and (not self.was_receiving or restarted))
        self.was_receiving = receiving
        self.ever_received |= receiving
        if row["failure_code"] is None:
            self.valid_frames += 1
        else:
            self.invalid_frames += 1
        return row, reset

    def _evaluate(self, row: dict, snapshot: dict, perception_ns: int | None) -> bool:
        raw, stamp = snapshot["raw_pose7"], snapshot["received_monotonic_ns"]
        controller = snapshot.get("controller_state")
        measurement = controller["measurement"] if controller is not None else None
        xyz = raw[:3] if raw is not None else None
        width = raw[6] if raw is not None else None
        ee_quaternion = None
        if self.topic == HARDWARE_STATE_TOPIC:
            if measurement is not None:
                xyz, width = measurement["ee_position_base_m"], measurement["gripper_width_m"]
                ee_quaternion = measurement["ee_quaternion_base_xyzw"]
            row.update(pause_sequence=controller.get("pause_sequence") if controller else None,
                       task_steps=controller.get("task_steps") if controller else None,
                       task_start_sequence=controller.get("task_start_sequence") if controller else None,
                       ee_quaternion_base_xyzw=ee_quaternion,
                       controller_status=None if controller is None else controller["controller_status"],
                       controller_session_id=None if controller is None else controller["session_id"],
                       controller_sequence=None if controller is None else controller["sequence"])
        status = snapshot["reader_status"]
        age_ns = None if stamp is None else time.monotonic_ns() - stamp
        age_ms = None if age_ns is None else age_ns / 1e6
        if age_ns is not None and age_ns >= 0:
            self.age_count += 1
            self.age_total_ms += age_ms
            self.age_max_ms = max(self.age_max_ms, age_ms)
        skew_ns = None if stamp is None or perception_ns is None else stamp - perception_ns
        row.update(connection=status, reader_session_id=snapshot["session_id"],
                   robot_state_sequence=snapshot["sequence"], raw_pose7=raw, ee_position_base_m=xyz,
                   robot_state_receive_monotonic_ns=stamp, robot_state_age_ms=age_ms,
                   state_perception_receive_skew_ms=None if skew_ns is None else skew_ns / 1e6,
                   gripper_width_m=width)
        code, reason = None, None
        if status != "receiving":
            code, reason = "robot_state_unavailable", f"reader status is {status}"
        elif not 0 <= age_ns <= self.max_age_s * 1e9:
            status = "stale"
            row["connection"] = status
            code, reason = "robot_state_stale", "ROS receive age is outside the configured limit"
        else:
            try:
                if snapshot["message_error"] is not None:
                    raise ValueError(snapshot["message_error"])
                if width is not None:
                    row["gripper_opening_ratio"] = gripper_ratio(width)
                if controller is not None and controller["controller_status"] in ("fault", "stopped", "closed"):
                    raise ValueError(f"hardware controller is {controller['controller_status']}")
                if skew_ns is None or abs(skew_ns) > self.max_skew_s * 1e9:
                    status = "skew"
                    code, reason = "robot_state_skew", "missing or excessive local state/camera receive skew"
                elif self.tcp_reference == "unavailable":
                    status = "tcp_unverified"
                    code, reason = "robot_tcp_unverified", "enable the explicit EE proxy for diagnostic inference"
                else:
                    tcp_base = np.asarray(xyz, dtype=np.float64)
                    if self.tcp_offset_ee_m is not None:
                        if ee_quaternion is None:
                            raise ValueError("measured EE XYZW quaternion is required for the TCP offset")
                        tcp_base = tcp_base + rotation_matrix_xyzw(ee_quaternion) @ self.tcp_offset_ee_m
                    point = transform_point(self.world_from_base, tcp_base)
                    row["tcp_position_base_m"] = tcp_base.tolist()
                    row["tcp_world_m"] = _position(point, "policy world TCP").tolist()
                    if width is None:
                        status = "gripper_unavailable"
                        code, reason = "robot_gripper_unavailable", "hardware controller does not report gripper width"
                    else:
                        status = "ok"
            except ValueError as exc:
                status = "invalid"
                code, reason = "robot_state_invalid", str(exc)
        row.update(status=status, failure_code=code, failure_reason=reason)
        return row["connection"] == "receiving"
