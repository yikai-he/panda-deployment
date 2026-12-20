"""Offline-only checks using synthetic configuration files."""
from dataclasses import replace
import sys

import pytest

from scripts import check_reach_motion as motion
from test_cartesian_home import rig


def test_historical_bounds_and_margin(rig):
    margins, first, errors, warnings = motion.check(rig.limits, 200)
    assert margins[2] == pytest.approx(-.051)
    assert first*1000 == pytest.approx(.046609006)
    assert len(errors) == 2
    assert any("活动目标" in w for w in warnings)
    limits = replace(rig.limits, workspace_min=(.2,-.5,.1), measured_ee_speed_limit_m_s=.01,
                     target_error_limit_m=.045)
    _, _, errors, warnings = motion.check(limits, 200)
    assert not errors
    assert len(warnings) == 1 and "静止" in warnings[0]
    assert len(motion.check(replace(limits, timeout=25), 200)[3]) == 2


def test_read_only_and_missing_file(rig, monkeypatch, capsys):
    for path in (rig.site, rig.site.parent / "missing.json"):
        before = rig.site.read_bytes()
        monkeypatch.setattr(sys, "argv", ["check", "--limits", str(path)])
        assert motion.main() == 2
        assert before == rig.site.read_bytes()
        output = capsys.readouterr().out
        assert ("[阻塞]" if path.exists() else "读取失败") in output


def test_ma20_motion_check_needs_no_reset_route(rig, monkeypatch, capsys):
    import json
    model = json.loads(rig.site.read_text())
    model.update(workspace_min_base_m=[.415, -.058, .129], workspace_max_base_m=[.455, -.018, .169],
                 measured_ee_speed_limit_m_s=.01)
    rig.site.write_text(json.dumps(model))
    monkeypatch.setattr(sys, "argv", ["check", "--limits", str(rig.site), "--steps", "8"])
    assert motion.main() == 1
    assert "[阻塞]" not in capsys.readouterr().out


@pytest.mark.parametrize("profile", ["baseline_a", "ma_normal"])
def test_builtin_check(profile, monkeypatch, capsys):
    monkeypatch.setattr(motion.Limits, "load", lambda *a, **k: pytest.fail("unexpected file load"))
    monkeypatch.setattr(sys, "argv", ["check", "--ma20-profile", profile, "--steps", "64"])
    assert motion.main() == 1
    output = capsys.readouterr().out
    assert "builtin://ma20/" + profile in output
    assert ("超过 40 mm/s 告警，超过 60 mm/s 触发停止" in output) == (profile == "ma_normal")
    assert "实测速度上限低于规划合速度上限" not in output
