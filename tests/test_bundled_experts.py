"""Reference actions from ManiSkill Actor.get_eval_action on CPU, seed 0.

Frames 0, 55 and 176 of demonstration 0 from lab-v3-four and
CPU development scene 2 for Button R8 and Window Close Push V3.
Hammer Real V2 Fix2 uses CPU development scene 0, steps 0, 24 and 52.
Window Open uses synthetic Home, approach and push observations.
Fixed tasks use hardware closed-pad widths in both frames.
"""
import json
from pathlib import Path

import numpy as np
import pytest

from panda_deployment.action_adapter import ActionAdapter
from panda_deployment.control_protocol import RobotMeasurement
from panda_deployment.lab_policy import LabPolicy
from panda_deployment.lab_tasks import ROOT, CLOSED_OFFSET
from scripts import lab_task


CASES = json.loads(Path(__file__).with_name("expert_parity.json").read_text())


@pytest.mark.parametrize("task", ["reach", "push_cuboid", "window_open", "window_close", "button", "hammer"])
def test_bundled_expert(task, tmp_path, monkeypatch, capsys):
    pytest.importorskip("torch")
    # Keep any private task overrides out of the default selection test.
    (tmp_path / "configs").mkdir()
    (tmp_path / "configs/tasks").symlink_to(ROOT / "configs/tasks")
    (tmp_path / "experts").symlink_to(ROOT / "experts")
    load = lab_task.load_task
    monkeypatch.setattr(lab_task, "load_task", lambda name, **kwargs: load(name, tmp_path, **kwargs))
    assert lab_task.main("policy", ["--task", task]) == 0
    report = json.loads(capsys.readouterr().out)
    path = ROOT / "experts" / task / "best.pt"
    assert report["checkpoint"] == str(path)
    assert report["source"] == "native_sac" and report["execution_disabled"]
    policy = LabPolicy(task, checkpoint=path)
    # Synthetic pad geometry for exercising the controller without site data.
    adapter = (ActionAdapter.lab_task(task, tcp_offset_ee_m=CLOSED_OFFSET) if policy.closed
               else ActionAdapter.lab_task(task, pad_offsets_by_width_m=[[0, 0, 0, -.08], [.085, 0, 0, -.06]]))
    for case in CASES[task]:
        obs = np.array(case["observation"], dtype=np.float32)
        action = policy.act(obs)
        np.testing.assert_allclose(action, case["action"], rtol=0, atol=1e-5)
        preview = policy.predict(obs)
        np.testing.assert_allclose(preview["masked_action"], action)
        measurement = RobotMeasurement(1, (.435, -.038, .149), (0, 0, 0, 1),
                                       (0,) * 7, (0,) * 7, None, float(obs[3]) * .085)
        candidate = adapter.preview(action, seed_tcp_world_m=obs[:3], measurement=measurement)
        np.testing.assert_allclose(candidate.candidate_target_base_m, preview["target_tcp_base_m"])
        np.testing.assert_allclose(candidate.delta_policy_world_m, action[:3] * .020, atol=1e-8)
        assert candidate.candidate_robotiq_rpr == round(255 * (float(action[3]) + 1) / 2)
        assert candidate.execution_disabled
    if policy.closed:
        obs[3] = 0.01
        with pytest.raises(ValueError, match="Opening"):
            policy.act(obs)


def test_wrong_expert_rejected():
    pytest.importorskip("torch")
    with pytest.raises(ValueError, match="task mismatch"):
        LabPolicy("hammer", checkpoint=ROOT / "experts/button/best.pt")
