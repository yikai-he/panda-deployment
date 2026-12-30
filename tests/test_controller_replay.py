"""Shared timing and geometry boundaries for controller replay."""
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from panda_deployment import franky_motion as fm
from panda_deployment.control_protocol import within_ttl

from helpers.hardware import Clock
@pytest.mark.parametrize("offset", [-1, 0, 1])
@pytest.mark.parametrize("measured,target", [
    ((0, 0, 0), (1, 0, 0)), ((1, 0, 0), (1, 0, 0)), ((1, 0, 0), (-1, 0, 0)),
    ((1, 0, 0), (0, 1, 0)), ((1, 0, 0), (0, 0, 0)), ((1, 2, 0), (2, 1, 0)),
])
def test_exact_budget(offset, measured, target):
    commanded = (0, 0, 0)
    cost = math.hypot(*target) + math.dist(measured, commanded)
    limit = float(np.nextafter(cost, math.inf if offset > 0 else 0)) if offset else cost
    limits = NS(translation_budget_m=limit, contains=lambda point: True)
    if offset < 0:
        with pytest.raises(ValueError, match="initial EE gap"):
            fm.check_translation(measured, commanded, target, limits, allow_zero=True)
    else:
        fm.check_translation(measured, commanded, target, limits, allow_zero=True)


def test_time_boundaries(monkeypatch):
    from scripts import ros_state_reader
    clock = Clock()
    monkeypatch.setattr(ros_state_reader, "time", clock)
    monkeypatch.setattr(fm, "time", clock)
    policy = dict(execution_mode="inference_only", action_valid=True, action_ready_monotonic_ns=clock.ns)
    limits = NS(state_age_ns=100_000_000)
    first = NS(host_observed_monotonic_ns=clock.ns, robot_time_ms=5, estimated_cartesian_velocity_base=None)
    clock.sleep(0.1)
    fm.check_sample_timing(first, None, limits)
    clock.ns += 1
    with pytest.raises(RuntimeError, match="stale"):
        fm.check_sample_timing(first, None, limits)
    clock.ns += 149_999_999
    assert ros_state_reader.valid_policy(policy, max_age_ns=250_000_000)
    clock.ns += 1
    assert not ros_state_reader.valid_policy(policy, max_age_ns=250_000_000)


def test_protocol_ttl_edges():
    assert not within_ttl(99, 100, 10)
    assert within_ttl(100, 100, 10)
    assert within_ttl(109, 100, 10)
    assert not within_ttl(110, 100, 10)
