import ast
from dataclasses import replace
from pathlib import Path

import pytest

from panda_deployment.control_protocol import RobotCommand, RobotMeasurement, RobotState, decode, encode
from panda_deployment.panda_controller import FrankyRobotBackend, MockRobotBackend, PandaController, SafetyLimits

NOW = 1_000_000_000
MS = 1_000_000
ORIENTATION = (0, 0, 0, 1)


@pytest.fixture
def sample():
    return RobotMeasurement(NOW, (0.25, 0.1, 0.3), ORIENTATION, (0,) * 7, (0,) * 7, (0,) * 6, 0.04)


@pytest.fixture
def limits():
    # Synthetic test volume and timing. These values have no hardware authority.
    return SafetyLimits((0, -0.5, 0), (0.5, 0.5, 0.5), 0.025, 0.3, 0.03, 130 * MS, 100 * MS, 150 * MS)


def command(controller, seq=1, **changes):
    kwargs = {"session_id": controller.session_id, "sequence": seq, "timestamp_ns": NOW,
              "valid_for_ns": 80 * MS, "target_ee_position_base_m": (0.255, 0.1, 0.3),
              "target_ee_quaternion_base_xyzw": ORIENTATION}
    kwargs.update(changes)
    return RobotCommand(**kwargs)


def test_full_state_and_absolute_command_wire_round_trip(sample, limits):
    published = []
    with PandaController(MockRobotBackend(sample), limits, publish_state=published.append) as controller:
        state = controller.tick(now_ns=NOW, monotonic_ns=NOW)
        assert state == published[-1] == decode(encode(state))
        assert (state.controller_status, state.valid, state.sequence) == ("disarmed", True, 1)
        assert state.measurement == sample
        outgoing = command(controller, target_gripper_width_m=0.035)
        assert decode(encode(outgoing)) == outgoing
        assert not controller.submit(outgoing, now_ns=NOW, monotonic_ns=NOW).accepted
        assert controller.backend.applied_count == 0
    with pytest.raises(ValueError, match="duplicate"):
        decode('{"schema_version":1,"schema_version":1}')
    with pytest.raises(ValueError, match="envelope"):
        decode('{"schema_version":2,"kind":"robot_state","payload":{}}')
    with pytest.raises(ValueError, match="valid measurement"):
        RobotState("test", 1, NOW, "disarmed", True)


@pytest.mark.parametrize("changes", [
    {"target_ee_position_base_m": (float("nan"), 0, 0)},
    {"target_ee_position_base_m": (0, 0)},
    {"target_ee_quaternion_base_xyzw": (0, 0, 0, 0)},
    {"sequence": True},
    {"valid_for_ns": 0},
    {"frame_id": "policy_world"},
])
def test_protocol_rejects_invalid_command_fields(sample, limits, changes):
    with PandaController(MockRobotBackend(sample), limits) as controller:
        with pytest.raises(ValueError):
            command(controller, **changes)


def test_mock_gate_rate_session_sequence_and_gripper(sample, limits):
    backend = MockRobotBackend(sample)
    with PandaController(backend, limits) as controller:
        assert controller.arm_mock(now_ns=NOW, monotonic_ns=NOW).accepted
        assert backend.target is None and backend.applied_count == backend.stop_count == 0
        assert controller.submit(command(controller, session_id="earlier"), now_ns=NOW,
                                 monotonic_ns=NOW).reason == "session_mismatch"
        first = command(controller, seq=2)
        assert controller.submit(first, now_ns=NOW, monotonic_ns=NOW).accepted
        assert backend.target == first
        for seq in (2, 1):
            assert controller.submit(command(controller, seq), now_ns=NOW,
                                     monotonic_ns=NOW).reason == "duplicate_or_out_of_order_command"
        early = command(controller, 3, timestamp_ns=NOW + 20 * MS)
        assert controller.submit(early, now_ns=NOW + 20 * MS,
                                 monotonic_ns=NOW + 20 * MS).reason == "command_rate_limit"
        grip = command(controller, 4, timestamp_ns=NOW + 50 * MS, target_gripper_width_m=0.03)
        assert controller.submit(grip, now_ns=NOW + 50 * MS,
                                 monotonic_ns=NOW + 50 * MS).reason == "gripper_mapping_unverified"
        next_target = command(controller, 5, timestamp_ns=NOW + 51 * MS, target_ee_position_base_m=(0.26, 0.1, 0.3),
                              target_ee_quaternion_base_xyzw=(0, 0, 1, 0))
        decision = controller.submit(next_target, now_ns=NOW + 51 * MS, monotonic_ns=NOW + 51 * MS)
        assert decision.accepted and decision.tracking_error_m == pytest.approx(0.01)
        assert backend.target == next_target and backend.applied_count == 2
        controller.stop()
        assert controller.status == "stopped" and backend.target is None
        assert not controller.arm_mock(now_ns=NOW + 51 * MS, monotonic_ns=NOW + 51 * MS).accepted
    assert backend.stop_count == 1 and backend.closed


@pytest.mark.parametrize(("stamp_offset", "ttl", "reason"), [
    (-80 * MS, 80 * MS, "expired_or_future_command"),
    (1, 80 * MS, "expired_or_future_command"),
    (0, 101 * MS, "command_validity_limit"),
])
def test_expired_future_and_oversized_validity(sample, limits, stamp_offset, ttl, reason):
    with PandaController(MockRobotBackend(sample), limits) as controller:
        controller.arm_mock(now_ns=NOW, monotonic_ns=NOW)
        rejected = command(controller, timestamp_ns=NOW + stamp_offset, valid_for_ns=ttl)
        assert controller.submit(rejected, now_ns=NOW, monotonic_ns=NOW).reason == reason
        assert controller.backend.applied_count == 0


@pytest.mark.parametrize(("limit_changes", "target", "reason"), [
    ({}, (0.51, 0.1, 0.3), "target_outside_workspace"),
    ({}, (0.28, 0.1, 0.3), "target_step_limit"),
    ({}, (0.27, 0.1, 0.3), "target_speed_limit"),
    ({"max_tracking_error_m": 0.004}, (0.255, 0.1, 0.3), "tracking_error_limit"),
])
def test_unsafe_target_fault_latches_and_blocks_restart(sample, limits, limit_changes, target, reason):
    backend = MockRobotBackend(sample)
    with PandaController(backend, replace(limits, **limit_changes)) as controller:
        controller.arm_mock(now_ns=NOW, monotonic_ns=NOW)
        rejected = command(controller, target_ee_position_base_m=target)
        assert controller.submit(rejected, now_ns=NOW, monotonic_ns=NOW).reason == reason
        assert controller.status == "fault" and controller.fault_reason == reason
        assert backend.applied_count == 0 and backend.stop_count == 1
        assert not controller.arm_mock(now_ns=NOW, monotonic_ns=NOW).accepted
        controller.stop()
        assert controller.status == "fault"


@pytest.mark.parametrize(("fault", "reason"), [
    ("stale", "invalid_or_stale_robot_state"),
    ("invalid", "invalid_or_stale_robot_state"),
    ("watchdog", "command_watchdog_timeout"),
    ("tracking", "tracking_error_limit"),
    ("speed", "actual_speed_limit"),
])
def test_watchdog_and_measurement_supervision_without_new_commands(sample, limits, fault, reason):
    backend = MockRobotBackend(sample)
    with PandaController(backend, limits) as controller:
        controller.arm_mock(now_ns=NOW, monotonic_ns=NOW)
        assert controller.submit(command(controller), now_ns=NOW, monotonic_ns=NOW).accepted
        if fault == "watchdog":
            # A duplicate neither applies nor resets the watchdog, even with fresh state.
            backend.measurement = replace(sample, timestamp_ns=NOW + 100 * MS)
            assert not controller.submit(command(controller), now_ns=NOW + 100 * MS,
                                         monotonic_ns=NOW + 100 * MS).accepted
            now = NOW + 150 * MS
        elif fault == "stale":
            now = NOW + 131 * MS
        else:
            now = NOW + 50 * MS
            changes = {"invalid": {"valid": False}, "tracking": {"ee_position_base_m": (0.4, 0.1, 0.3)},
                       "speed": {"cartesian_velocity_base": (0.4, 0, 0, 0, 0, 0)}}
            backend.measurement = replace(sample, timestamp_ns=now, **changes[fault])
        status = controller.tick(now_ns=now, monotonic_ns=now)
        assert status.controller_status == "fault" and status.fault_reason == reason
        assert backend.target is None and backend.stop_count == 1


def test_context_exit_releases_mock_on_interrupt_and_rejects_unknown_backends(sample, limits):
    backend = MockRobotBackend(sample)
    with pytest.raises(KeyboardInterrupt):
        with PandaController(backend, limits) as controller:
            controller.arm_mock(now_ns=NOW, monotonic_ns=NOW)
            raise KeyboardInterrupt
    assert backend.closed and backend.stop_count == 1
    controller.close()
    assert backend.stop_count == 1
    with pytest.raises(ValueError, match="must be confirmed"):
        FrankyRobotBackend.connect(None, "mock-address")
    with pytest.raises(ValueError, match="expected a MockRobotBackend"):
        PandaController(object(), limits)
    with pytest.raises(AttributeError):
        controller.backend = object()


@pytest.mark.parametrize("filename", ["control_protocol.py", "panda_controller.py"])
def test_robot_side_modules_parse_with_python38_grammar(filename):
    module = Path(__file__).resolve().parents[1] / "src" / "panda_deployment" / filename
    ast.parse(module.read_text(encoding="utf-8"), filename=filename, feature_version=(3, 8))
