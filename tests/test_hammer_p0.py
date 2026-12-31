import json

import pytest

from offline_experiments.hammer_contact.compare_p0 import compare, summary


def test_p0_isolates_reference_opening_and_gripper_dispatch(tmp_path):
    data = dict(session_id="test", accepted=True, submission_tcp_world_m=[0., .6, .08],
                commanded_tcp_world_m=[.003, .6, .076], target_tcp_world_m=[0., .6, .07],
                target_ee_position_base_m=[.44, 0., .14], active_robotiq_rpr=42)
    rows = [dict(event="receipt", data=dict(data, command_sequence=i, target_robotiq_rpr=g, gripper_dispatch=d))
            for i, (g, d) in enumerate([(42, "sent"), (70, "awaiting_echo"), (70, "pre_echo_state")])]
    rows.append(dict(rows[0], event="result"))
    path = tmp_path / "execution.jsonl"
    path.write_text("".join(json.dumps(r)+"\n" for r in rows))
    run = compare(tmp_path)
    stats = summary(run["steps"])
    assert stats["accepted"] == 3 and stats["latest_sends"] == 2 and stats["old_goal_mismatch"] == 2
    assert stats["max_relative_shift_mm"] == pytest.approx(5.)
    assert run["steps"][0]["relative_dz_mm"] == pytest.approx(-4.)
    assert run["steps"][0]["fixed_open_ee_shift_mm"] == pytest.approx(-9.75)
    path.write_text(path.read_text().replace("test", "other", 1))
    with pytest.raises(ValueError, match="session"):
        compare(tmp_path)
