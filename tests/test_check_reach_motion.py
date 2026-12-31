"""Offline-only checks using synthetic configuration files."""
from dataclasses import replace
import sys

import pytest

from maintenance import check_reach_motion as motion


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


def test_builtin_check(monkeypatch, capsys):
    monkeypatch.setattr(motion.Limits, "load", lambda *a, **k: pytest.fail("unexpected file load"))
    monkeypatch.setattr(sys, "argv", ["check", "--steps", "64"])
    assert motion.main() == 1
    output = capsys.readouterr().out
    assert "builtin://lab/reach" in output
    assert "home_tolerance_m=0.003" in output
    assert "(0.05, 0.05, 0.05)" in output
    assert "超过 40 mm/s 告警，超过 80 mm/s 触发停止" in output
    assert "实测速度上限低于规划合速度上限" not in output


@pytest.mark.parametrize("gap, remaining, code", [("60", "0.58", 1), ("59", "-0.42", 2)])
def test_clearance_estimate(monkeypatch, capsys, gap, remaining, code):
    monkeypatch.setattr(sys, "argv", ["check", "--steps", "8", "--clearance-mm", gap, "--ee-z-mm", "148.42"])
    assert motion.main() == code
    assert f"估算净空 {remaining} mm" in capsys.readouterr().out


@pytest.mark.parametrize("args", [["--ee-z-mm", "148"], ["--clearance-mm", "nan", "--ee-z-mm", "148"]])
def test_invalid_clearance(monkeypatch, args):
    monkeypatch.setattr(sys, "argv", ["check", *args])
    with pytest.raises(SystemExit):
        motion.main()
