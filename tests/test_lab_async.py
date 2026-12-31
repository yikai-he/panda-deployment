import json
import time
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from panda_deployment.lab_async import DecisionClock, Latest, StateHistory, run_live
from panda_deployment.action_adapter import PadCalibration
from panda_deployment.lab_tasks import HOME_TASKS, DYNAMIC_TASKS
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


def test_alignment_wait_for_one_new_sample_without_extrapolation():
    from threading import Thread
    h = StateHistory(None)
    t = time.monotonic_ns()
    h.add(state(t, .4))
    stamp = t + 5_000_000

    def publish():
        time.sleep(.008)
        h.add(state(t + 10_000_000, .6))

    worker = Thread(target=publish)
    worker.start()
    try:
        h.wait_for_bracket(stamp, t + 6_000_000, task="hammer")
        row, _, bracket = h.aligned(stamp, t + 12_000_000)
        assert bracket == [t, t + 10_000_000]
        assert row["tcp_base_m"][0] == pytest.approx(.5)
        assert not h.wait_for_bracket(stamp, t + 15_000_000, task="hammer")
    finally:
        worker.join()


def test_camera_wait_requires_remaining_time_but_state_accepts_exact_limit(monkeypatch):
    history = StateHistory(None)
    history.add(state(10))
    waits = []
    monkeypatch.setattr(history.lock, "wait_for", lambda predicate, timeout: waits.append(timeout))
    for age in (-1, 200_000_000, 200_000_001):
        assert not history.wait_for_bracket(20, 20 + age, task="hammer")
    assert history.wait_for_bracket(20, 20 + 199_999_999, task="hammer")
    assert waits == [1e-9]

    history.add(state(30))
    assert history.aligned(20, 10 + 200_000_000)[2] == [10, 30]
    for now in (29, 10 + 200_000_001):
        with pytest.raises(ValueError, match="stale or sparse"):
            history.aligned(20, now)


def test_alignment_timeout_never_reuses_old_state_or_crosses_session():
    h = StateHistory(None)
    h.add(state(10))
    assert h.wait_for_bracket(20, 25, task="hammer")
    with pytest.raises(ValueError, match="outside robot history"):
        h.aligned(20, 26_000_000)
    assert not h.wait_for_bracket(20, 201_000_000, task="hammer")
    h.add(state(30, session="changed"))
    assert not h.wait_for_bracket(20, 35, task="hammer")
    with pytest.raises(ValueError):
        h.aligned(20, 35)

def test_ready_refresh_precedes_action_tick_and_keeps_action_period(monkeypatch):
    from unittest.mock import Mock
    from panda_deployment.control_protocol import CAMERA_MAX_AGE_NS
    from panda_deployment.lab_async import PERIOD

    latest = Latest(["hammer_body", "nail_disk"])
    latest.publish(replace(frame(1), acquisition_monotonic_ns=0), poses("hammer", 1), 38.)
    first = latest.read()
    # An 83 ms old sample expires before the next 125 ms action tick.
    due = 83_000_000 + PERIOD
    assert due > CAMERA_MAX_AGE_NS
    now = [83_000_000]
    monkeypatch.setattr(time, "monotonic_ns", lambda: now[0])
    stop = Mock()

    def arrive(predicate, timeout):
        assert not predicate() and timeout == .125
        now[0] += 40_000_000
        latest.publish(replace(frame(2), acquisition_monotonic_ns=80_000_000), poses("hammer", 2), 43.)
        assert predicate()

    monkeypatch.setattr(latest.lock, "wait_for", arrive)
    refreshed = latest.wait_tick(first, due, stop, waiting_for_arm=True)
    assert refreshed == 123_000_000
    assert refreshed - latest.read().frame.acquisition_monotonic_ns == 43_000_000
    stop.wait.assert_not_called()
    # After arming, new perception frames must not advance policy execution.
    assert latest.wait_tick(first, refreshed + PERIOD, stop, waiting_for_arm=False) == refreshed + PERIOD
    stop.wait.assert_called_once_with(.125)


@pytest.mark.parametrize("task", HOME_TASKS)
def test_ready_wait_requires_matching_samples(monkeypatch, task):
    h = StateHistory(None)
    def sample(t, status):
        return dict(state(t), controller_status=status, controller_sequence=t, status="ok")
    h.add(sample(10, "disarmed"))
    with pytest.raises(ValueError, match="outside robot history"):
        h.aligned(20, 25)

    def arrive(predicate, timeout):
        assert 0 < timeout <= .025
        h.add(sample(30, "disarmed"))
        return predicate()

    monkeypatch.setattr(h.lock, "wait_for", arrive)
    assert h.wait_for_bracket(20, 25, task=task, waiting_for_arm=True)
    row, _, bracket = h.aligned(20, 35)
    assert bracket == [10, 30]
    assert row["robot_state"]["controller_status"] == "disarmed"
    h.add(sample(40, "armed"))
    def timeout(predicate, timeout):
        assert not predicate()
        return False

    monkeypatch.setattr(h.lock, "wait_for", timeout)
    for waiting in (False, True):
        assert h.wait_for_bracket(45, 50, task=task, waiting_for_arm=waiting) == (task in DYNAMIC_TASKS)
    assert "robot_state" not in h.aligned(35, 50)[0]
