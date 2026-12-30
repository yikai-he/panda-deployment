import json
import math
import subprocess
import sys

import pytest

from helpers.cartesian import frame
from scripts.controller_state_test import inspect_states, ROOT


def data(yaw=0., change=None, count=101):
    rows = []
    q = [-.07, .003, -.017, -2.61, 0., 2.61, .699-yaw]
    for i in range(count):
        r = vars(frame(i, yaw, q=q, q_d=q, dq_d=[0.]*7, last_motion_errors=[]))
        r.update(time=i, robot_mode="Idle", O_T_EE_d=r["O_T_EE"][:])
        if i == 17 and change:
            r.update(change)
        rows.append(json.dumps(r))
    return "\n".join(rows).encode()


@pytest.mark.parametrize("yaw", [0., math.pi/2])
def test_controller_only_reads(yaw):
    out = inspect_states("button", data(yaw))
    assert out["controller_samples"] == 6 and out["controller_status"] == "disarmed"
    assert out["execution_disabled"] and not out["motion_authorized"]
    assert out["wrist_factor"] == .05
    assert out["task_home"] == (not yaw)
    assert out["preview_j7_delta_deg"] == (90. if yaw else None)


@pytest.mark.parametrize("change", [
    {"robot_mode": "Reflex"}, {"joint_collision": [1]*7},
    {"O_T_EE_d": [0]*16}, {"dq_d": [.100001]*7}, {"dq": [-.100001]*7}, {"current_errors": ["fault"]},
    {"time": 16}, {"cartesian_contact": [1]*6},
])
def test_reject_fault_between_controller_samples(change):
    with pytest.raises(ValueError):
        inspect_states("button", data(change=change))


@pytest.mark.parametrize("args", [["controller", "--state-only", "--start"],
                                   ["controller", "--confirm-fci-and-collision-settings"], ["run"]])
def test_no_live_fallback(args):
    p = subprocess.run([ROOT/"scripts/lab", "button", *args], capture_output=True)
    assert p.returncode == 2 and b"quarantined" in p.stderr


def test_button_replay_without_numpy_typing(tmp_path):
    recording = tmp_path / "input.jsonl"
    recording.write_bytes(data())
    code = """
import numpy
import runpy
import sys
sys.modules['numpy.typing'] = None
sys.argv = sys.argv[1:]
runpy.run_path(sys.argv[0], run_name="__main__")
"""
    result = subprocess.run(
        [sys.executable, "-B", "-c", code, ROOT / "scripts/controller_state_test.py",
         "button", "--replay", recording],
        capture_output=True, text=True, check=True,
    )
    report = json.loads(result.stdout)
    assert report["controller_status"] == "disarmed"
    assert report["execution_disabled"] and report["preview_j7_delta_deg"] is None


@pytest.mark.parametrize("task,deg,action,delta", [
    ("window_open", 0, "wrist", -90), ("window_open", 90, "none", None),
    ("window_close", 90, "none", None), ("window_close", 87, "home", None), ("window_close", 30, "wrist", -60),
    ("button", 0, "none", None), ("button", 3, "home", None), ("button", 30, "wrist", 30)])
def test_startup_preview_matches_controller(task, deg, action, delta):
    result = inspect_states(task, data(math.radians(deg)))
    assert result["home_action"] == action
    assert result["preview_j7_delta_deg"] == pytest.approx(delta)
    assert result["execution_disabled"] and not result["motion_authorized"]


@pytest.mark.parametrize("gap,bad", [(True, False), (False, True), (True, True)])
def test_capture_diagnostics_distinguish_timing_and_transforms(gap, bad):
    rows = [json.loads(line) for line in data().splitlines()]
    if gap:
        for row in rows[64:]:
            row["time"] += 3
    if bad:
        rows[17]["O_T_EE_c"][15] = 0
    rows[17].update(dq=[-.1]*7, dq_d=[.1]*7)
    payload = "\n".join(map(json.dumps, rows)).encode()
    if bad:
        with pytest.raises(ValueError, match="invalid_bottom_rows"):
            inspect_states("button", payload)
    else:
        report = inspect_states("button", payload)
        assert not report["sampling_continuous"] and report["missing_ms"] == 3
        assert report["gaps_after_index_ms"] == [(63, 4)]


@pytest.mark.parametrize("index,dt", [(94, 2), (63, 4)])
def test_gaps_do_not_mask_robot_errors(tmp_path, index, dt):
    rows = [json.loads(line) for line in data().splitlines()]
    for row in rows[index+1:]:
        row["time"] += dt - 1
    rows[17]["dq"][6] = -.019
    rows[18]["dq_d"][6] = -.008
    rows[19]["current_errors"] = ["cartesian_reflex"]
    path = tmp_path / "capture.jsonl"
    path.write_text("\n".join(map(json.dumps, rows)))
    cmd = [sys.executable, "-B", ROOT/"scripts/controller_state_test.py", "button"]
    result = subprocess.run([*cmd, "--diagnose", path], capture_output=True, check=True, text=True)
    report = json.loads(result.stdout)
    assert report["execution_disabled"] and not report["motion_authorized"]
    assert not report["sampling_continuous"] and not report["controller_checked"]
    assert report["gaps_after_index_ms"] == [[index, dt]] and report["missing_ms"] == dt-1
    assert report["last_poses"]["O_T_EE"]["orientation_error_deg"] == pytest.approx(0)
    assert report["peak_abs_measured_dq7_rad_s"] == .019
    assert report["peak_abs_desired_dq7_rad_s"] == .008
    assert report["current_errors"] == ["cartesian_reflex"]
    assert "home_action" not in report and "preview_j7_delta_deg" not in report
    strict = subprocess.run([*cmd, "--replay", path], capture_output=True)
    assert strict.returncode and b"sample 19: mode, error, contact or collision" in strict.stderr
    conflict = subprocess.run([*cmd, "--diagnose", path, "--read", "invalid"], capture_output=True)
    assert conflict.returncode == 2


def test_diagnostic_refuses_invalid_rotation():
    from scripts.controller_state_test import diagnose_recording
    invalid = [0.] * 15 + [1.]
    with pytest.raises(ValueError, match="sample 17: O_T_EE_d"):
        diagnose_recording("button", data(change={"O_T_EE_d": invalid}))


def test_packaged_reader_matches_pinned_binary_and_source():
    import hashlib
    import zipfile
    from panda_deployment.state_review import HASH
    from panda_deployment.franky_sdk import FILES, RUNTIME

    source = ROOT / "offline_experiments/franky_091/state_review"
    package = ROOT / "src/panda_deployment"
    with zipfile.ZipFile(ROOT / "scripts/panda-state-review.pyz") as archive:
        assert hashlib.sha256(archive.read("state_read")).hexdigest() == HASH
        for name in ("read.cpp", "buffer.hpp"):
            assert archive.read(name) == (source / name).read_bytes()
        assert archive.read("__main__.py") == (package / "state_review.py").read_bytes()
        assert set(archive.namelist()) == {"state_read", "read.cpp", "buffer.hpp", "__main__.py", "runtime.json"}
        libs = {key: value for key, value in FILES.items() if key.startswith("libs/")}
        assert json.loads(archive.read("runtime.json")) == dict(runtime=RUNTIME.name, files=libs)


def test_capture_uses_repository_reader(monkeypatch, tmp_path, capsys):
    from scripts import controller_state_test as cli

    def fake_capture(address, archive):
        assert address == "192.0.2.1"
        assert archive == tmp_path / "scripts/panda-state-review.pyz"
        return data(count=10)

    monkeypatch.setattr(cli, "ROOT", tmp_path)
    monkeypatch.setattr(cli, "check_sdk", lambda: {"matches_target_python_abi_and_versions": True})
    monkeypatch.setattr(cli, "capture", fake_capture)
    monkeypatch.setattr(sys, "argv", ["test", "button", "--read", "192.0.2.1"])
    cli.main()
    report = json.loads(capsys.readouterr().out.split("\n", 1)[1])
    assert report["execution_disabled"] and not report["motion_authorized"]
    assert report["samples"] == 10 and report["span_ms"] == 9
    assert report["controller_samples"] == 2


def test_opti_state_only_loads_address_without_ros(tmp_path):
    import os
    import shutil
    scripts = tmp_path / "scripts"
    scripts.mkdir()
    for name in ("lab", "lab_startup_common.sh"):
        shutil.copy(ROOT / "scripts" / name, scripts)
    (scripts / "controller_state_test.py").write_text("import sys; print(*sys.argv[1:])")
    local = tmp_path / "configs/local"
    local.mkdir(parents=True)
    (local / "opti.env").write_text("PANDA_ROBOT_ADDRESS=192.0.2.1\n")
    env = {"PATH": os.environ["PATH"], "PANDA_ROBOT_ADDRESS": "192.0.2.2"}
    cmd = [scripts / "lab", "button", "controller", "--state-only"]
    assert subprocess.check_output(cmd, env=env).strip() == b"button --read 192.0.2.1"
    (local / "opti.env").write_text("exit 99\n")
    (scripts / "panda_hardware_controller.py").write_text("import sys; print(*sys.argv[1:])")
    assert subprocess.check_output([scripts / "lab", "button", "stop"], env=env).strip() == b"xyz-access --stop"


def test_retired_joint_home_has_no_fallback():
    result = subprocess.run([ROOT / "scripts/panda_reset", "--joint-home", "--execute"], capture_output=True)
    assert result.returncode == 2 and b"retired" in result.stderr


@pytest.mark.parametrize("degrees,accepted", [(.3, True), (.5, True), (.501, False)])
def test_window_open_readonly_home_boundary(degrees, accepted):
    result = inspect_states("window_open", data(math.pi / 2 + math.radians(degrees)))
    assert result["task_home"] is accepted
    assert result["home_action"] == ("none" if accepted else "home")


@pytest.mark.parametrize("count", [9, 11, 101])
def test_live_requires_exactly_ten_samples(count):
    with pytest.raises(ValueError, match="expected 10 samples"):
        inspect_states("reach", data(count=count), live=True)


def test_ten_sample_gap_and_last_pose():
    rows = [json.loads(line) for line in data(count=10).splitlines()]
    rows[-1]["time"] += 1
    rows[-1]["O_T_EE"][12] += .0001
    rows[5]["dq"][3] = -.1

    def inspect():
        return inspect_states("reach", "\n".join(map(json.dumps, rows)).encode(), live=True)

    result = inspect()
    assert result["gaps_after_index_ms"] == [(8, 2)]
    assert result["home_distance_mm"] == pytest.approx(.1)
    rows[5]["dq"][3] = -.10001
    with pytest.raises(ValueError, match="sample 5: joint motion"):
        inspect()


@pytest.mark.parametrize("count", [9, 10, 101])
def test_isolated_reader_archive_replay(tmp_path, count):
    recording = tmp_path / "synthetic.jsonl"
    recording.write_bytes(data(count=count))
    result = subprocess.run(
        [sys.executable, "-I", "-B", ROOT / "scripts/panda-state-review.pyz", "--replay", recording],
        cwd=tmp_path, capture_output=True, text=True, timeout=10,
    )
    if count == 9:
        assert result.returncode != 0 and "expected 10 or 101 samples" in result.stderr
    else:
        assert result.returncode == 0, result.stderr
        summary = json.loads(result.stdout)
        assert summary["samples"] == count
        assert summary["execution_disabled"] and not summary["motion_authorized"]
