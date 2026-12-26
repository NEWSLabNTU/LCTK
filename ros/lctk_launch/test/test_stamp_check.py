"""Per-topic stamp sanity (Constellation #6)."""

import numpy as np
from lctk_launch.stamp_check import StampLimits, analyze

RECEIVED = np.arange(0.0, 10.0, 0.1) + 1000.0


def _check(stamps):
    return analyze("/t", RECEIVED, stamps, StampLimits())


def test_synced_topic_passes():
    assert not _check(RECEIVED - 0.02).problems


def test_a_clock_ahead_is_flagged_as_future_stamps():
    result = _check(RECEIVED + 0.2)
    assert any("future" in p for p in result.problems)


def test_a_clock_behind_is_flagged_as_latency():
    result = _check(RECEIVED - 3.0)
    assert any("latency" in p for p in result.problems)


def test_a_clock_running_fast_is_flagged_as_drift():
    result = _check(RECEIVED - 0.05 - 0.005 * (RECEIVED - RECEIVED[0]))
    assert any("drifts" in p for p in result.problems)


def test_too_few_messages_cannot_pass():
    result = analyze("/t", RECEIVED[:2], RECEIVED[:2], StampLimits())
    assert result.problems
