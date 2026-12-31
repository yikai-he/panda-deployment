"""State and command payloads and episode timing using the Python 3.8 standard library."""

import json
import math
from dataclasses import asdict, dataclass
from typing import Optional, Tuple

from .lab_tasks import CONTROL, LAB_POLICY_IDS, DYNAMIC_POLICIES, STREAM_POLICIES

SCHEMA_VERSION = 1
RECOVERY_NS = 15_000_000_000
# Independent Lab age limits. Compare timestamps within their own clock domain.
CAMERA_MAX_AGE_NS = 200_000_000
LAB_STATE_MAX_AGE_NS = 200_000_000
READY_MAX_AGE_NS = 200_000_000
REGISTRATION_HOLD_MAX_AGE_NS = 200_000_000
ROBOT_BASE = "robot_base"
THRESHOLD_TOPIC = "/panda_hardware/threshold_report"
HARDWARE_STATE_TOPIC = "/panda_hardware/state"
HARDWARE_RESULT_TOPIC = "/panda_hardware/result"
ACTION_PREVIEW_TOPIC = "/panda_hardware/action_preview"
ACTION_PREVIEW_RESULT_TOPIC = "/panda_hardware/action_preview_result"
COMMAND_TTL_NS = 1_000_000_000
ACTION_PREVIEW_TTL_NS = 1_000_000_000
POLICY_HZ = 20
PERIOD_NS = 1_000_000_000 // POLICY_HZ
PUSH_TASK = "panda-push-cube-v3"
REACH_TASK = "panda-reach-v3"
LAB_REACH_TASK = LAB_POLICY_IDS["reach"]
REACH_TASKS = (REACH_TASK, LAB_REACH_TASK)
MEASURED_POLICIES = (*REACH_TASKS, *STREAM_POLICIES)
CONTROLLER_STATES = ("disarmed", "armed", "moving", "stopped", "fault", "closed")

XYZ = Tuple[float, float, float]
Quaternion = Tuple[float, float, float, float]


def within_ttl(now_ns, stamp_ns, ttl_ns):
    """Caller supplies both stamps from the same clock. Upper endpoint is exclusive."""
    return 0 <= now_ns - stamp_ns < ttl_ns


def positive_int(value, name):
    if type(value) is not int or not 0 < value < 2**63:
        raise ValueError(f"{name} must be a positive signed 64-bit integer")
    return value


def finite_number(value, name):
    if type(value) not in (float, int):
        raise ValueError(f"{name} must be a finite number")
    try:
        if math.isfinite(value):
            return float(value)
    except OverflowError:
        pass
    raise ValueError(f"{name} must be a finite number")


def finite_vector(value, count, name):
    if not isinstance(value, (tuple, list)) or len(value) != count:
        raise ValueError(f"{name} must have {count} finite components")
    return tuple(finite_number(x, name) for x in value)


def unit_quaternion(value, name):
    quaternion = finite_vector(value, 4, name)
    if not math.isclose(math.hypot(*quaternion), 1.0, rel_tol=0.0, abs_tol=1e-5):
        raise ValueError(f"{name} must be a unit XYZW quaternion")
    return quaternion


def check_session_id(session_id):
    if not isinstance(session_id, str) or not session_id.strip() or len(session_id) > 128:
        raise ValueError("session_id must identify one controller session")


def check_header(session_id, sequence, timestamp_ns, frame_id):
    check_session_id(session_id)
    positive_int(sequence, "sequence")
    positive_int(timestamp_ns, "timestamp_ns")
    if frame_id != ROBOT_BASE:
        raise ValueError("frame_id must be robot_base")


@dataclass(frozen=True)
class RobotMeasurement:
    timestamp_ns: int
    ee_position_base_m: XYZ
    ee_quaternion_base_xyzw: Quaternion
    joint_positions_rad: Tuple[float, ...]
    joint_velocities_rad_s: Tuple[float, ...]
    cartesian_velocity_base: Optional[Tuple[float, ...]]  # linear XYZ m/s, angular XYZ rad/s
    gripper_width_m: Optional[float]
    valid: bool = True
    robot_mode: Optional[str] = None
    commanded_ee_quaternion_base_xyzw: Optional[Quaternion] = None

    def __post_init__(self):
        positive_int(self.timestamp_ns, "measurement timestamp_ns")
        for field, count in (("ee_position_base_m", 3), ("joint_positions_rad", 7), ("joint_velocities_rad_s", 7)):
            object.__setattr__(self, field, finite_vector(getattr(self, field), count, field))
        field = "cartesian_velocity_base"
        if getattr(self, field) is not None:
            object.__setattr__(self, field, finite_vector(getattr(self, field), 6, field))
        field = "ee_quaternion_base_xyzw"
        object.__setattr__(self, field, unit_quaternion(getattr(self, field), field))
        if self.gripper_width_m is not None:
            width = finite_number(self.gripper_width_m, "gripper_width_m")
            if width < 0:
                raise ValueError("invalid gripper width")
            object.__setattr__(self, "gripper_width_m", width)
        if type(self.valid) is not bool or (self.robot_mode is not None and not isinstance(self.robot_mode, str)):
            raise ValueError("invalid measurement validity or robot mode")
        field = "commanded_ee_quaternion_base_xyzw"
        if getattr(self, field) is not None:
            object.__setattr__(self, field, unit_quaternion(getattr(self, field), field))


@dataclass(frozen=True)
class RobotState:
    session_id: str
    sequence: int
    timestamp_ns: int
    controller_status: str
    valid: bool
    measurement: Optional[RobotMeasurement] = None
    fault_reason: Optional[str] = None
    frame_id: str = ROBOT_BASE

    task_steps: Optional[int] = None
    task_start_sequence: Optional[int] = None
    pause_sequence: Optional[int] = None
    start_policy: Optional[str] = None

    @classmethod
    def from_payload(cls, payload):
        if not isinstance(payload, dict):
            raise ValueError("robot state payload must be an object")
        fields = payload.copy()
        if fields.get("measurement") is not None:
            fields["measurement"] = RobotMeasurement(**fields["measurement"])
        return cls(**fields)

    def __post_init__(self):
        check_header(self.session_id, self.sequence, self.timestamp_ns, self.frame_id)
        if self.start_policy is not None and (
                self.start_policy not in LAB_POLICY_IDS.values() or self.controller_status != "disarmed"
                or not self.valid or self.fault_reason is not None):
            raise ValueError("invalid Lab gripper start state")
        if self.pause_sequence is not None:
            positive_int(self.pause_sequence, "pause_sequence")
            if (self.controller_status != "moving" or self.task_steps is None or not self.valid
                    or self.pause_sequence > self.sequence or self.fault_reason):
                raise ValueError("invalid pause acknowledgement")
        if self.task_steps is not None or self.task_start_sequence is not None:
            if (type(self.task_steps) is not int or not 0 <= self.task_steps <= CONTROL["horizon"]
                    or type(self.task_start_sequence) is not int or not 0 <= self.task_start_sequence < self.sequence):
                raise ValueError("invalid task progress")
        if self.controller_status not in CONTROLLER_STATES or type(self.valid) is not bool:
            raise ValueError("invalid controller status or state validity")
        if self.measurement is not None and not isinstance(self.measurement, RobotMeasurement):
            raise ValueError("invalid robot measurement")
        if self.valid and (self.measurement is None or not self.measurement.valid):
            raise ValueError("valid state requires a valid measurement")
        if self.measurement is not None and self.measurement.timestamp_ns != self.timestamp_ns:
            raise ValueError("state and measurement timestamps must agree")
        if self.fault_reason is not None and not isinstance(self.fault_reason, str):
            raise ValueError("fault_reason must be text")


@dataclass(frozen=True)
class RobotCommand:
    session_id: str
    sequence: int
    timestamp_ns: int
    valid_for_ns: int
    target_ee_position_base_m: XYZ
    target_ee_quaternion_base_xyzw: Quaternion
    target_gripper_width_m: Optional[float] = None
    frame_id: str = ROBOT_BASE

    def __post_init__(self):
        check_header(self.session_id, self.sequence, self.timestamp_ns, self.frame_id)
        positive_int(self.valid_for_ns, "valid_for_ns")
        xyz = "target_ee_position_base_m"
        quat = "target_ee_quaternion_base_xyzw"
        object.__setattr__(self, xyz, finite_vector(getattr(self, xyz), 3, xyz))
        object.__setattr__(self, quat, unit_quaternion(getattr(self, quat), quat))
        if self.target_gripper_width_m is not None:
            width = finite_number(self.target_gripper_width_m, "target_gripper_width_m")
            if width < 0:
                raise ValueError("target_gripper_width_m must be nonnegative")
            object.__setattr__(self, "target_gripper_width_m", width)


@dataclass(frozen=True)
class RegistrationHold:
    session_id: str
    state_sequence: int
    task_start_sequence: int
    policy_task: str

    def __post_init__(self):
        check_session_id(self.session_id)
        positive_int(self.state_sequence, "state_sequence")
        if (type(self.task_start_sequence) is not int or not 0 <= self.task_start_sequence < self.state_sequence
                or self.policy_task not in LAB_POLICY_IDS.values()):
            raise ValueError("invalid registration hold")


@dataclass(frozen=True)
class ActionPreview:
    session_id: str
    state_sequence: int
    request_id: str
    action: Tuple[float, float, float, float]
    execute_xyz: bool = False
    task: bool = False
    policy_task: Optional[str] = None
    tcp_offset_ee_m: Optional[XYZ] = None
    finish: Optional[str] = None
    pad_calibration_id: Optional[str] = None
    resume_sequence: Optional[int] = None
    stop_step: Optional[int] = None

    def __post_init__(self):
        check_session_id(self.session_id)
        positive_int(self.state_sequence, "state_sequence")
        if (not isinstance(self.request_id, str) or len(self.request_id) != 32
                or any(c not in "0123456789abcdef" for c in self.request_id)):
            raise ValueError("request_id must be a UUID hex string")
        object.__setattr__(self, "action", finite_vector(self.action, 4, "action"))
        if type(self.execute_xyz) is not bool:
            raise ValueError("execute_xyz must be boolean")
        if type(self.task) is not bool or (self.task and not self.execute_xyz):
            raise ValueError("task requires XYZ execution")
        if self.stop_step is not None and (
                type(self.stop_step) is not int or not 1 <= self.stop_step <= CONTROL["horizon"]
                or not self.task or self.policy_task not in LAB_POLICY_IDS.values()):
            raise ValueError("invalid Lab stop step")
        if self.resume_sequence is not None:
            positive_int(self.resume_sequence, "resume_sequence")
            if not self.task or self.policy_task not in LAB_POLICY_IDS.values() or self.state_sequence <= self.resume_sequence:
                raise ValueError("resume requires a new Lab task observation")
        if self.execute_xyz and self.policy_task in STREAM_POLICIES:
            if not self.task or any(abs(x) > 1 for x in self.action):
                raise ValueError("Lab requires bounded task actions")
            if self.policy_task in DYNAMIC_POLICIES:
                digest = self.pad_calibration_id
                if (self.tcp_offset_ee_m is not None or not isinstance(digest, str) or len(digest) != 64
                        or any(c not in "0123456789abcdef" for c in digest)):
                    raise ValueError("Dynamic gripper requires dynamic pad calibration without tcp_offset_ee_m")
            else:
                if self.action[3] != 1 or self.pad_calibration_id is not None:
                    raise ValueError("fixed-closed Lab requires the closed gripper action")
                object.__setattr__(self, "tcp_offset_ee_m", finite_vector(self.tcp_offset_ee_m, 3, "tcp_offset_ee_m"))
            if self.finish is not None:
                raise ValueError("Lab completion is controlled by the authorized step budget")
        elif self.finish is not None or self.tcp_offset_ee_m is not None or self.pad_calibration_id is not None:
            raise ValueError("unexpected task execution metadata")
        elif self.policy_task is not None and self.policy_task not in (PUSH_TASK, *REACH_TASKS):
            if self.execute_xyz or self.policy_task not in LAB_POLICY_IDS.values():
                raise ValueError("unsupported action policy task")



@dataclass(frozen=True)
class CommandReceipt:
    session_id: str
    timestamp_ns: int
    command_session_id: Optional[str]
    command_sequence: Optional[int]
    accepted: bool
    controller_status: str
    reason: Optional[str] = None
    tracking_error_m: Optional[float] = None
    motion_completion: str = "not_reported"

    def __post_init__(self):
        check_header(self.session_id, 1, self.timestamp_ns, ROBOT_BASE)
        if (self.command_session_id is None) != (self.command_sequence is None):
            raise ValueError("receipt requires both command identity fields or neither")
        if self.command_session_id is not None:
            check_header(self.command_session_id, self.command_sequence, self.timestamp_ns, ROBOT_BASE)
        if (type(self.accepted) is not bool or self.controller_status not in CONTROLLER_STATES
                or self.motion_completion != "not_reported"
                or (self.accepted and (self.command_sequence is None or self.reason is not None))
                or (not self.accepted and (not isinstance(self.reason, str) or not self.reason))):
            raise ValueError("invalid command receipt")
        if self.tracking_error_m is not None and finite_number(self.tracking_error_m, "tracking_error_m") < 0:
            raise ValueError("tracking_error_m must be nonnegative")


@dataclass(frozen=True)
class MotionResult:
    session_id: str
    command_sequence: int
    timestamp_ns: int
    status: str
    reason: Optional[str] = None
    final_error_m: Optional[float] = None
    gripper_status: Optional[str] = None
    gripper_gpo: Optional[int] = None
    detail: Optional[str] = None

    def __post_init__(self):
        check_header(self.session_id, self.command_sequence, self.timestamp_ns, ROBOT_BASE)
        if self.status not in ("completed", "stopped", "failed"):
            raise ValueError("invalid motion result status")
        if (self.status == "completed" and self.reason is not None
                or self.status != "completed" and not isinstance(self.reason, str)):
            raise ValueError("invalid motion result reason")
        if self.detail is not None and (self.status != "failed" or not isinstance(self.detail, str)
                                        or not 1 <= len(self.detail) <= 512 or not self.detail.isprintable()):
            raise ValueError("invalid motion result detail")
        if self.final_error_m is not None and finite_number(self.final_error_m, "final_error_m") < 0:
            raise ValueError("final_error_m must be nonnegative")
        if self.gripper_gpo is not None and (type(self.gripper_gpo) is not int or not 0 <= self.gripper_gpo <= 255):
            raise ValueError("invalid Robotiq feedback position")


def encode(message):
    kinds = {RegistrationHold: "registration_hold", RobotState: "robot_state", RobotCommand: "robot_command",
             CommandReceipt: "command_receipt", MotionResult: "motion_result", ActionPreview: "action_preview"}
    kind = kinds.get(type(message))
    if kind is None:
        raise ValueError("unsupported control message")
    payload = asdict(message)
    if kind == "action_preview":
        for field in ("execute_xyz", "task", "policy_task", "tcp_offset_ee_m", "finish", "pad_calibration_id", "resume_sequence", "stop_step"):
            if not payload[field]:
                del payload[field]
    if kind == "motion_result" and payload["detail"] is None:
        del payload["detail"]
    if kind == "motion_result" and payload["gripper_status"] is None:
        del payload["gripper_status"], payload["gripper_gpo"]
    if kind == "robot_state" and payload["start_policy"] is None:
        del payload["start_policy"]
    if kind == "robot_state" and payload["pause_sequence"] is None:
        del payload["pause_sequence"]
    if kind == "robot_state" and payload["task_steps"] is None:
        del payload["task_steps"], payload["task_start_sequence"]
    if kind == "robot_state" and payload["measurement"] is not None:
        for field in ("robot_mode", "commanded_ee_quaternion_base_xyzw"):
            if payload["measurement"][field] is None:
                del payload["measurement"][field]
    return json.dumps({"schema_version": SCHEMA_VERSION, "kind": kind, "payload": payload},
                      separators=(",", ":"), allow_nan=False)


def decode(text):
    if not isinstance(text, str) or len(text) > 8192:
        raise ValueError("invalid control message length")

    def unique_keys(pairs):
        fields = dict(pairs)
        if len(fields) != len(pairs):
            raise ValueError("duplicate control message field")
        return fields

    envelope = json.loads(text, object_pairs_hook=unique_keys)
    if (not isinstance(envelope, dict) or set(envelope) != {"schema_version", "kind", "payload"}
            or type(envelope["schema_version"]) is not int or envelope["schema_version"] != SCHEMA_VERSION
            or not isinstance(envelope["payload"], dict)):
        raise ValueError("invalid control message envelope")
    payload = envelope["payload"]
    try:
        if envelope["kind"] == "registration_hold":
            return RegistrationHold(**payload)
        if envelope["kind"] == "robot_state":
            return RobotState.from_payload(payload)
        if envelope["kind"] == "robot_command":
            return RobotCommand(**payload)
        if envelope["kind"] == "command_receipt":
            return CommandReceipt(**payload)
        if envelope["kind"] == "motion_result":
            return MotionResult(**payload)
        if envelope["kind"] == "action_preview":
            return ActionPreview(**payload)
    except TypeError as exc:
        raise ValueError("invalid control message fields") from exc
    raise ValueError("unsupported control message kind")


@dataclass
class TaskProgress:
    period_ns: int
    limit: int
    accepted: int = 0
    next_ns: int = 0
    last_message_ns: int = 0
    last_arm_ns: int = 0
    start_sequence: Optional[int] = None  # Set by the live controller after arming.

    @property
    def remaining(self):
        return self.limit - self.accepted

    def limit_for(self, stop_step):
        return self.limit if stop_step is None else min(self.limit, stop_step)

    def accept(self, submitted_ns, arm_submitted, *, stop_step=None):
        """Only an accepted action can shorten the grant, including a gripper-only action."""
        limit = self.limit_for(stop_step)
        if limit <= self.accepted:
            raise ValueError("No authorized steps remaining")
        self.limit = limit
        self.accepted += 1
        interval = submitted_ns - self.last_message_ns if self.last_message_ns else None
        arm_interval = None
        if arm_submitted:
            if self.last_arm_ns:
                arm_interval = submitted_ns - self.last_arm_ns
            self.last_arm_ns = submitted_ns
        self.last_message_ns = submitted_ns
        self.next_ns = submitted_ns + self.period_ns
        return interval, arm_interval

    def completion_due(self, now_ns):
        return not self.remaining and now_ns >= self.next_ns

    def window_wait_ns(self, now_ns, poll_ns):
        """Keep the last two sleeps within half a poll and one poll when possible."""
        remaining = self.next_ns - now_ns
        if remaining <= 0:
            return poll_ns
        half = poll_ns // 2
        if poll_ns < remaining < poll_ns + half:
            return remaining - half
        return max(half, min(poll_ns, remaining))


def episode_outcome(status, reason):
    """Classify controller termination only. Physical task success needs separate evidence."""
    if status == "stopped" and reason == "task_success":
        return "success"
    if status == "stopped" and reason == "task_step_limit":
        return "horizon"
    if status == "stopped" and reason == "stop_requested":
        return "manual_stop"
    if reason in ("task_action_rejected", "command_rejected"):
        return "action_rejected"
    if reason == "motion_completion_timeout":
        return "motion_timeout"
    if reason == "perception_recovery_timeout":
        return "perception_timeout"
    if reason == "xyz_action_sender_disconnected":
        return "sender_lost"
    if reason in ("controlled_stop_failed", "controlled_stop_not_stationary",
                  "controlled_stop_state_failed", "robotiq_stop_unconfirmed"):
        return "stop_unconfirmed"
    return "fault"
