import importlib.util
import io
import json
import math
import socket
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import PropertyMock

import pytest

from panda_deployment import franky_sdk

from panda_deployment.franky_readonly import (
    FrankyReadOnlyBackend,
    FrankyStateReadError,
    read_robotiq_registers,
)


def raw_echo(time_ms=500, x=0.25, angle_rad=0.5):
    cosine, sine = math.cos(angle_rad), math.sin(angle_rad)
    return {
        "O_T_EE": [cosine, sine, 0, 0, -sine, cosine, 0, 0,
                   0, 0, 1, 0, x, -0.125, 0.75, 1],
        "q": [0.1 * i for i in range(7)],
        "dq": [-0.1 * i for i in range(7)],
        "O_dP_EE_c": [0, 0, 0, 0, 0, -0.5],
        "time": time_ms,
        "robot_mode": "Idle",
        "current_errors": [],
        "last_motion_errors": ["joint_reflex"],
    }


class Errors:
    def __init__(self, names):
        self.names = names

    def __repr__(self):
        return json.dumps(self.names)


def native(raw):
    fields = dict(raw)
    if fields["time"] is not None:
        fields["time"] = SimpleNamespace(to_msec=lambda: raw["time"])
    fields["robot_mode"] = SimpleNamespace(name=fields["robot_mode"])
    for name in ("current_errors", "last_motion_errors"):
        fields[name] = Errors(raw[name])
    return SimpleNamespace(**fields)


def test_native_read_once_from_borrowed_robot():
    expected = raw_echo()
    state = PropertyMock(return_value=native(expected))
    robot = type("BorrowedRobot", (), {"state": state})()
    reader = FrankyReadOnlyBackend.from_existing_robot(robot)
    state.assert_not_called()
    sample = reader.read_state()
    state.assert_called_once_with()
    assert sample.source == "franky_robot_state"
    assert sample.frame_id == "robot_base"
    assert sample.ee_position_base_m == pytest.approx((0.25, -0.125, 0.75))
    assert sample.ee_quaternion_base_xyzw == pytest.approx((0, 0, math.sin(0.25), math.cos(0.25)))
    assert sample.joint_positions_rad == pytest.approx(expected["q"])
    assert sample.joint_velocities_rad_s == pytest.approx(expected["dq"])
    assert sample.robot_time_ms == 500
    assert sample.host_observed_monotonic_ns > 0
    assert sample.host_observed_unix_ns > 0
    assert sample.robot_mode == "Idle"
    assert sample.current_errors == ()
    assert sample.last_motion_errors == ("joint_reflex",)
    assert sample.commanded_cartesian_velocity_base.angular_rad_s == (0, 0, -0.5)
    assert sample.estimated_cartesian_velocity_base is None
    assert sample.velocity_unavailable_reason == "first_sample"
    assert sample.gripper_width_measured_m is None
    assert sample.execution_disabled is True


def test_velocity_uses_base_relative_rotation_across_pi_and_robot_time():
    samples = iter([
        native(raw_echo(angle_rad=math.pi - 0.05)),
        native(raw_echo(600, x=0.27, angle_rad=math.pi + 0.05)),
    ])
    reader = FrankyReadOnlyBackend(lambda: next(samples))
    reader.read_state()
    sample = reader.read_state()
    assert sample.velocity_dt_ms == 100
    assert sample.velocity_unavailable_reason is None
    assert sample.estimated_cartesian_velocity_base.linear_m_s == pytest.approx((0.2, 0, 0))
    assert sample.estimated_cartesian_velocity_base.angular_rad_s == pytest.approx((0, 0, 1))
    assert sample.commanded_cartesian_velocity_base.linear_m_s == (0, 0, 0)


def test_time_discontinuities_and_missing_measurements_are_explicit():
    samples = iter([
        raw_echo(50),
        raw_echo(50, x=0.5),
        raw_echo(60),
        raw_echo(49),
        raw_echo(None),
        raw_echo(55),
        {k: v for k, v in raw_echo(56).items() if k in ("O_T_EE", "q", "dq")},
    ])
    reader = FrankyReadOnlyBackend(lambda: next(samples), source="libfranka_echo")
    assert reader.read_state().velocity_unavailable_reason == "first_sample"
    repeated = reader.read_state()
    assert repeated.velocity_unavailable_reason == "robot_time_repeated"
    assert repeated.estimated_cartesian_velocity_base is None
    assert reader.read_state().estimated_cartesian_velocity_base.linear_m_s == (0, 0, 0)
    assert reader.read_state().velocity_unavailable_reason == "robot_time_regressed"
    assert reader.read_state().velocity_unavailable_reason == "robot_time_unavailable"
    assert reader.read_state().velocity_unavailable_reason == "first_sample"
    missing = reader.read_state()
    assert missing.robot_time_ms is None
    assert missing.commanded_cartesian_velocity_base is None
    assert missing.robot_mode is None
    assert missing.current_errors is None
    assert missing.last_motion_errors is None


@pytest.mark.parametrize("changes", [
    {"O_T_EE": [0] * 16},
    {"q": [0] * 6},
    {"dq": [0] * 6 + [math.nan]},
    {"O_dP_EE_c": [0] * 5 + [math.inf]},
    {"time": -1},
    {"time": True},
    {"robot_mode": 1},
    {"current_errors": [0]},
])
def test_bad_state_rejected(changes):
    reader = FrankyReadOnlyBackend(lambda: dict(raw_echo(), **changes), source="libfranka_echo")
    with pytest.raises(FrankyStateReadError) as failure:
        reader.read_state()
    assert isinstance(failure.value.__cause__, ValueError)


def test_sdk_exception_breaks_velocity_history_and_interrupt_propagates():
    def read():
        yield native(raw_echo(500))
        yield RuntimeError("no hardware in this test")
        yield native(raw_echo(600))
        yield KeyboardInterrupt()

    samples = read()

    def source():
        item = next(samples)
        if isinstance(item, BaseException):
            raise item
        return item

    reader = FrankyReadOnlyBackend(source)
    reader.read_state()
    with pytest.raises(FrankyStateReadError) as failure:
        reader.read_state()
    assert isinstance(failure.value.__cause__, RuntimeError)
    assert reader.read_state().velocity_unavailable_reason == "first_sample"
    with pytest.raises(KeyboardInterrupt):
        reader.read_state()


def test_robotiq_registers_keep_request_encoder_and_current_separate():
    registers = dict(gACT=1, gGTO=1, gSTA=3, gOBJ=2, gFLT=0, gPR=200, gPO=150, gCU=20)
    sample = read_robotiq_registers(SimpleNamespace(**registers))
    assert sample["registers"] == registers
    assert sample["host_observed_monotonic_ns"] > 0
    assert sample["width_measured_m"] is None
    assert sample["width_estimated_m"] is None
    for invalid in (-1, 256, True, None):
        with pytest.raises(ValueError, match="gPO"):
            read_robotiq_registers(SimpleNamespace(**dict(registers, gPO=invalid)))


@pytest.fixture
def cli():
    path = Path(__file__).resolve().parents[1] / "maintenance" / "check_franky_readonly.py"
    spec = importlib.util.spec_from_file_location("check_franky_readonly", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_echo_cli_decodes_only_local_data(cli, tmp_path, capsys):
    capture = tmp_path / "capture.jsonl"
    capture.write_text(json.dumps(raw_echo()) + "\nDone.\n")
    assert cli.main(["--from-echo", str(capture)]) == 0
    sample = json.loads(capsys.readouterr().out)
    assert sample["source"] == "libfranka_echo"
    assert sample["current_errors"] == []
    assert sample["execution_disabled"] is True
    assert cli.main(["--from-echo", str(capture), "--require-complete"]) == 1
    assert "incomplete echo run" in capsys.readouterr().err


def test_echo_cli_fails_incomplete_or_invalid_recordings(cli):
    rows = [json.dumps(raw_echo(500 + i)) for i in range(101)]
    assert cli.decode_echo(rows + ["Done."], io.StringIO(), require_complete=True) == 101
    with pytest.raises(ValueError, match="incomplete echo run"):
        cli.decode_echo(rows, io.StringIO(), require_complete=True)
    with pytest.raises(ValueError, match="line 1"):
        cli.decode_echo(["connection error"], io.StringIO())
    with pytest.raises(ValueError, match="no state samples"):
        cli.decode_echo(["Done."], io.StringIO())
    with pytest.raises(ValueError, match="unexpected output after Done"):
        cli.decode_echo(rows + ["Done.", rows[-1]], io.StringIO())


def test_sdk_probe_identifies_actual_loaded_libraries(cli):
    assert franky_sdk._loaded_libfranka_versions(
        "aa-bb r-xp 0 00:01 1 /pkg/libfranka-123.so.0.13.3\n"
        "cc-dd r-xp 0 00:01 1 /pkg with spaces/libfranka.so.0.9.2\n"
        "cc-ee rw-p 0 00:01 1 /pkg with spaces/libfranka.so.0.9.2\n"
        "ee-ff rw-p 0 00:01 0 [stack]\n"
    ) == ["0.13.3", "0.9.2"]
    assert franky_sdk._loaded_libfranka_versions(
        "aa-bb r-xp 0 00:01 1 /pkg/libfranka.so.0.9\n"
    ) == ["unknown"]


def test_sdk_check_introspects_robot_without_constructing_reading_or_opening_socket(
    cli, monkeypatch, capsys,
):
    def forbidden(*args, **kwargs):
        pytest.fail("SDK probe attempted hardware access")

    class Robot:
        __init__ = forbidden
        state = property(forbidden)

    state_type = type("RobotState", (), {
        field: property(forbidden)
        for field in ("O_T_EE", "O_T_EE_d", "O_T_EE_c", "q", "q_d", "dq", "dq_d", "O_dP_EE_c", "time", "robot_mode",
                      "current_errors", "last_motion_errors")
    })
    duration_type = type("Duration", (), {"to_msec": forbidden})
    monkeypatch.setitem(sys.modules, "franky", SimpleNamespace(
        Robot=Robot, RobotState=state_type, Duration=duration_type, __file__="mock",
    ))
    monkeypatch.setattr(socket, "socket", forbidden)
    monkeypatch.setattr(franky_sdk, "load_project_sdk", lambda: sys.modules["franky"])
    monkeypatch.setattr(franky_sdk, "_loaded_libfranka_versions", lambda _: ["0.9.2"])

    assert cli.main(["--check-sdk"]) == (0 if sys.version_info[:2] == (3, 8) else 1)
    report = json.loads(capsys.readouterr().out)
    assert report["missing_api_members"] == []
    assert report["loaded_libfranka_versions"] == ["0.9.2"]
    assert report["execution_disabled"] is True


def desk_echo():
    return dict(raw_echo(),
                F_T_NE=[.7071, -.7071, 0, 0, .7071, .7071, 0, 0, 0, 0, 1, 0, 0, 0, .1034, 1],
                NE_T_EE=[1, 0, 0, 0, 0, -1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1],
                F_T_EE=[.7071, -.7071, 0, 0, -.7071, -.7071, 0, 0, 0, 0, -1, 0, 0, 0, .1034, 1],
                O_T_EE=[.999989, .000429559, -.00133009, 0,
                        -.000429527, .999990, .000024079, 0,
                        .00133011, -.0000235078, .999999, 0,
                        .434607, -.0379029, .148571, 1])


def test_desk_echo_corrects_only_offline_pose(cli):
    row = desk_echo()
    output = io.StringIO()
    rows = [json.dumps(dict(row, time=i)) for i in range(101)]
    assert cli.decode_echo(rows + ["Done."], output, require_complete=True) == 101
    result = json.loads(output.getvalue().splitlines()[-1])
    assert result["raw_O_T_EE"] == row["O_T_EE"]
    assert result["rotation_correction"] == "desk_0.7071_echo_only"
    assert result["ee_position_base_m"] == row["O_T_EE"][12:15]
    assert result["joint_positions_rad"] == row["q"]
    assert result["execution_disabled"] is True
    with pytest.raises(FrankyStateReadError):
        FrankyReadOnlyBackend(lambda: native(row)).read_state()


@pytest.mark.parametrize("key,index,value", [
    ("F_T_NE", 0, .707), ("NE_T_EE", 5, 1), ("F_T_EE", 14, .1),
    ("O_T_EE", 0, .998), ("O_T_EE", 15, 2),
])
def test_unrelated_transform_errors_still_fail(cli, key, index, value):
    row = desk_echo()
    row[key][index] = value
    with pytest.raises(ValueError, match="invalid state"):
        cli.decode_echo([json.dumps(row)], io.StringIO())


def test_desk_echo_reflection_rejected(cli):
    row = desk_echo()
    for i in range(3):
        row["O_T_EE"][i] *= -1
    with pytest.raises(ValueError, match="determinant"):
        cli.decode_echo([json.dumps(row)], io.StringIO())
