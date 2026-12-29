"""When the live solver solves: periodically, once finally when data stops, or not at all.

The decision lives in ``ConstellationSolver._tick``; it is exercised here on a stand-in
that carries only the state it reads, so no ROS graph is needed (#155, #156).
"""

from __future__ import annotations

import threading

import pytest

node = pytest.importorskip("lctk_constellation.node")


class _Loop:
    """The state `_tick` reads, and a record of the solves it asks for."""

    def __init__(self, now: float):
        self.lock = threading.Lock()
        self.solving = False
        self.observations = list(range(100))
        self.rejection_edits = 0
        self.solved_version = None
        self.final_version = None
        self.last_arrival = now
        self.last_solve_start = float("-inf")
        self.solve_period_s = 15.0
        self.final_after_idle_s = 10.0
        self.requests: list[bool] = []

    _version = node.ConstellationSolver._version
    _tick = node.ConstellationSolver._tick

    def _maybe_solve(self, final: bool = False):
        self.requests.append(final)
        self.last_solve_start = clock.now
        version = self._version()
        self.solved_version = version
        if final:
            self.final_version = version


class _Clock:
    now = 1000.0


clock = _Clock()


@pytest.fixture(autouse=True)
def fake_time(monkeypatch):
    clock.now = 1000.0
    monkeypatch.setattr(node.time, "monotonic", lambda: clock.now)


def test_data_still_arriving_solves_once_per_period():
    loop = _Loop(clock.now)
    loop._tick()
    assert loop.requests == [False]
    loop.observations.append(0)
    loop.last_arrival = clock.now = 1005.0
    loop._tick()
    assert loop.requests == [False], "within the period: no solve"
    loop.observations.append(0)
    loop.last_arrival = clock.now = 1016.0
    loop._tick()
    assert loop.requests == [False, False]


def test_unchanged_data_is_not_solved_again():
    loop = _Loop(clock.now)
    loop._tick()
    clock.now = 1009.0
    loop.last_arrival = 1008.0
    loop._tick()
    assert loop.requests == [False]


def test_the_final_solve_runs_once_when_observations_stop():
    loop = _Loop(clock.now)
    loop._tick()
    clock.now = 1011.0
    loop._tick()
    assert loop.requests == [False, True]
    clock.now = 1100.0
    loop._tick()
    assert loop.requests == [False, True], "nothing new: no more solves"


def test_new_data_after_the_final_solve_starts_over():
    loop = _Loop(clock.now)
    clock.now = 1011.0
    loop._tick()
    assert loop.requests == [True]
    loop.observations.append(0)
    loop.last_arrival = clock.now = 1050.0
    loop._tick()
    assert loop.requests == [True, False]
    clock.now = 1061.0
    loop._tick()
    assert loop.requests == [True, False, True]


def test_a_rejection_after_the_final_solve_is_solved_finally_again():
    loop = _Loop(clock.now)
    clock.now = 1011.0
    loop._tick()
    loop.rejection_edits += 1
    clock.now = 1012.0
    loop._tick()
    assert loop.requests == [True, True]


def test_nothing_runs_while_a_solve_is_in_progress_or_before_any_data():
    loop = _Loop(clock.now)
    loop.solving = True
    loop._tick()
    loop.solving = False
    loop.last_arrival = None
    loop._tick()
    assert loop.requests == []
