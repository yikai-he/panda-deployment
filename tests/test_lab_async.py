import json
import time
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from panda_deployment.lab_async import DecisionClock, Latest, StateHistory, run_live
from panda_deployment.action_adapter import PadCalibration
from panda_deployment.perception.interfaces import TrackingStatus

from helpers.perception import state, session, frame, poses


def test_history_alignment_no_extrapolation_or_cross_session():
    h = StateHistory(PadCalibration([[0,0,0,-.07], [.08,0,0,-.05]]))
    h.add(state(10, .4, 0))
    h.add(state(30, .6, .08))
    sample, gen, bracket = h.aligned(20, 35)
    np.testing.assert_allclose(sample["tcp_base_m"], [.5,0,.14])
    assert sample["width_m"] == .04 and bracket == [10,30]
    for stamp, now in [(9, 35), (31,35), (20, 210000000)]:
        with pytest.raises(ValueError):
            h.aligned(stamp, now)
    h.add(state(40, session="second"))
    with pytest.raises(ValueError):
        h.aligned(35, 40)
    assert h.aligned(40, 40)[1] > gen
    h.add(dict(state(41), failure_code="stale"))
    with pytest.raises(ValueError, match="stale"):
        h.aligned(40, 42)


@pytest.mark.parametrize("task", ["reach", "hammer"])
def test_slow_register_loss_overwrite_and_recovery(task, tmp_path):
    d = session(tmp_path, task)
    h = StateHistory(d.pads)
    clock = DecisionClock(d)
    latest = Latest(d.builder.targets)

    def publish(i, status=TrackingStatus.TRACKED):
        stamp = i * 125000000
        h.add(state(stamp))
        frame_poses = poses(task, i)
        k = d.builder.targets[0]
        if status == TrackingStatus.TRACKING_FAILED:
            frame_poses[k] = replace(frame_poses[k], status=status, valid=False, T_frame_object=None)
        else:
            frame_poses[k] = replace(frame_poses[k], status=status)
        latest.publish(replace(frame(i), acquisition_monotonic_ns=stamp), frame_poses, 10)
        return stamp

    def tick(now):
        return clock.tick(latest.read(), h, now)

    assert tick(publish(1))["scheduler"] == "initializing"
    first = tick(publish(2))
    assert "preview" in first and "policy" not in first
    assert tick(375000000)["scheduler"] == "no_new_frame"
    assert tick(1050000000)["scheduler"] == "stale"
    assert d.episode.steps == 1
    assert tick(publish(9, TrackingStatus.TRACKING_FAILED))["scheduler"] == "lost"
    assert tick(publish(10, TrackingStatus.REREGISTERED))["scheduler"] == "recovering"
    publish(11)
    assert "preview" in tick(publish(12))
    publish(13, TrackingStatus.TRACKING_FAILED)
    publish(14, TrackingStatus.REREGISTERED)
    publish(15)
    recovered = tick(publish(16))
    obs = recovered["observation"]
    assert obs[:18] == obs[18:36] and obs[36:] == first["observation"][36:]
    assert d.episode.steps == 3


def test_threaded_delay(tmp_path):
    d = session(tmp_path)
    d.reader.sample = lambda stamp: (state(stamp), None)

    class Source:
        dropped_frames = 0

        def request_stop(self):
            self.stopped = True

        def __iter__(self):
            for i in range(18):
                time.sleep(.025)
                yield replace(frame(i), acquisition_monotonic_ns=time.monotonic_ns())

    def process(f):
        time.sleep(.45 if f.frame_number == 8 else .012)
        return poses("reach", f.frame_number)

    source = Source()
    summary = run_live(source, lambda: SimpleNamespace(process_frame=process), d, tmp_path)
    records = list(map(json.loads, (tmp_path / "frames.jsonl").read_text().splitlines()))
    assert source.stopped and summary["frames"] == 18
    assert summary["scheduler"]["stale"] >= 1 and summary["previews"] >= 1
    assert summary["timing_ms"]["perception"]["p99"] > 200
    assert all(("preview" in row) == (row["scheduler"] == "tracking") for row in records)
    assert all(row["age_ms"] <= 200 for row in records if "preview" in row)


def test_stale_tracking_requires_two_new_samples(tmp_path):
    d = session(tmp_path)
    clock = DecisionClock(d)
    h = StateHistory(None)
    latest = Latest(["cube"])

    def publish(i):
        stamp = i * 100000000
        h.add(state(stamp))
        latest.publish(replace(frame(i), acquisition_monotonic_ns=stamp), poses("reach", i), 10)
        return stamp

    publish(1)
    publish(2)
    assert "preview" in clock.tick(latest.read(), h, 220000000)
    assert clock.tick(latest.read(), h, 600000000)["scheduler"] == "stale"
    publish(7)
    assert clock.tick(latest.read(), h, 720000000)["scheduler"] == "recovering"
    publish(8)
    recovered = clock.tick(latest.read(), h, 820000000)
    assert recovered["observation"][:18] == recovered["observation"][18:36]


def test_worker_failure_is_propagated_and_source_stopped(tmp_path):
    d = session(tmp_path)
    d.reader.sample = lambda stamp: (state(stamp), None)
    source = SimpleNamespace(stopped=False)
    source.request_stop = lambda: setattr(source, "stopped", True)

    def fail():
        raise RuntimeError("model initialization failed")

    with pytest.raises(RuntimeError, match="model initialization failed"):
        run_live(source, fail, d, tmp_path)
    assert source.stopped
