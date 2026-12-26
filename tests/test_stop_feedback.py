"""Offline checks for Reach stop feedback and synchronized measurements."""
import csv
from itertools import product
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from panda_deployment.diagnostics import EpisodeDiagnostics


def test_sweep():
    folder = Path(__file__).resolve().parents[1] / "offline_experiments/phase6c"
    with (folder / "p1.csv").open() as f:
        rows = {r["vaj"]: r for r in csv.DictReader(f)}
    assert set(rows) == {"".join(c) for c in product("SMF", repeat=3)}
    with (folder / "results.csv").open() as f:
        original = list(csv.DictReader(f))
    for label, profile in (("SSS", "site"), ("MMM", "ma05"), ("FFF", "sdk")):
        row = rows[label]
        x = [float(r["dx_mm"]) for r in original if r["profile"] == profile and r["case"].startswith("x")]
        assert float(row["first_x_mm"]) == pytest.approx(x[0])
        assert float(row["x_1s_mm"]) == pytest.approx(sum(x))
        assert float(row["stop_peak_mm"]) > 0
    assert all(r["conflicts"] for r in rows.values())


def test_stop_endpoint_is_not_peak():
    d = EpisodeDiagnostics()
    def sample(ms, x):
        return NS(robot_time_ms=ms, host_observed_monotonic_ns=ms*10**6, ee_position_base_m=(x,0,0))
    d.stop_observation(sample(10,0), sample(10,.1), 12*10**6)
    assert d.stop_feedback is None
    d.stop_observation(sample(10,0), sample(35,.003), 12*10**6)
    assert d.stop_feedback["net_m"] == .003
    assert d.stop_feedback["peak_excursion_m"] is None
    assert d.stop_feedback["to_idle_sample_ms"] == 23
    assert d.stop_feedback["pre_sample_age_ms"] == 2


def test_trace_needs_synchronized_feedback():
    from offline_experiments.phase6c.stop_trace import measure
    episode = dict(controller_session_id="a", stop_confirmed=True, stop_feedback=dict(
        start_robot_ms=5, idle_robot_ms=7, before_ee_m=[0,0,0], idle_ee_m=[0,0,0]))
    rows = [dict(controller_session_id="a", robot_time_ms=t, ee_base_m=[x,0,0])
            for t,x in [(5,0), (6,.001), (7,0)]]
    result = measure(episode, rows)
    assert result == dict(sample_count=3, sampled_peak_excursion_mm=1, sampled_path_mm=2, net_mm=0)
    for bad in (rows[::2], rows[:-1], rows*2, [dict(rows[0],controller_session_id="b"), *rows[1:]]):
        with pytest.raises(ValueError):
            measure(episode, bad)
    with pytest.raises(ValueError):
        measure(dict(episode, stop_confirmed=False), rows)
