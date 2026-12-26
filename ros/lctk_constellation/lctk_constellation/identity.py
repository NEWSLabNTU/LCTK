"""LiDAR board identity by target-model selection (Constellation #28).

A LiDAR cannot read an ArUco id. With several boards of different sizes, the session
runs one detector per (LiDAR, target), and each detector fits its own target model to
whatever square cluster it finds, so two detectors can claim one physical board. The
claim whose model fits better (lower RMS point-to-model distance) names the board.

One frame's comparison is fragile: a hand over the plate or a grazing angle can make
the right model fit worse for a moment. So claims are grouped into *conflicts* (same
sensor, near-simultaneous, same place), conflicts are linked into tracks, and each
track is decided by a vote in which only clean frames count:

- a frame votes only if its best fit is clearly better than the runner-up
  (``min_margin``), so targets that look alike at long range abstain;
- a frame whose best fit is much worse than the track's typical fit (``occlusion``)
  is treated as occluded and abstains;
- a track needs ``min_votes`` clean votes, and the winner ``min_share`` of them: a
  split vote means fit noise, not the targets, would be deciding.

The winning target keeps its claims in the whole track and the losing claims are
dropped. A track with no clean vote is dropped entirely: an unknown identity is
refused, never guessed.
"""

from __future__ import annotations

from collections import defaultdict
from dataclasses import dataclass, field

import numpy as np

from .observations import LidarObservation, Observation


@dataclass
class IdentityOptions:
    max_dt: float = 0.06  # claims this close in time can be the same frame
    max_distance: float = 0.3  # and this close in space the same cluster
    track_gap: float = 0.5  # conflicts further apart in time start a new track
    max_speed: float = 1.5  # board speed allowed when linking conflicts, m/s
    min_margin: float = 0.15  # best fit must beat the runner-up by this fraction
    occlusion: float = 2.0  # best fit worse than this times the track median abstains
    min_votes: int = 3  # a track needs this many clean votes
    min_share: float = 0.75  # and the winner this share of them


@dataclass
class IdentityReport:
    tracks: int = 0
    decided: int = 0
    ambiguous: int = 0
    dropped_claims: int = 0
    votes: dict = field(default_factory=dict)  # (sensor, track index) -> {board: votes}
    incidence_dropped: int = 0  # set by the solver's incidence filter


def resolve(
    observations: list[Observation], opts: IdentityOptions | None = None
) -> tuple[list[Observation], IdentityReport]:
    """Drop losing and undecidable LiDAR claims; everything else passes through."""
    opts = IdentityOptions() if opts is None else opts
    report = IdentityReport()
    by_sensor: dict[str, list[int]] = defaultdict(list)
    for i, o in enumerate(observations):
        if isinstance(o, LidarObservation):
            by_sensor[o.sensor].append(i)
    drop: set[int] = set()
    for sensor, idx in by_sensor.items():
        if len({observations[i].board for i in idx}) < 2:
            continue  # one target only: nothing to tell apart
        conflicts = _conflicts(observations, idx, opts)
        for k, track in enumerate(_tracks(observations, conflicts, opts)):
            report.tracks += 1
            winner, votes = _vote(observations, track, opts)
            report.votes[(sensor, k)] = votes
            members = [i for conflict in track for i in conflict]
            if winner is None:
                report.ambiguous += 1
                drop.update(members)
            else:
                report.decided += 1
                drop.update(i for i in members if observations[i].board != winner)
    report.dropped_claims = len(drop)
    kept = [o for i, o in enumerate(observations) if i not in drop]
    return kept, report


def _conflicts(observations, idx, opts) -> list[list[int]]:
    """Groups of claims by different targets on one cluster at one instant."""
    idx = sorted(idx, key=lambda i: observations[i].stamp)
    used: set[int] = set()
    out = []
    for a_pos, a in enumerate(idx):
        if a in used:
            continue
        group = [a]
        oa = observations[a]
        for b in idx[a_pos + 1 :]:
            ob = observations[b]
            if ob.stamp - oa.stamp > opts.max_dt:
                break
            if b in used or any(observations[g].board == ob.board for g in group):
                continue
            if np.linalg.norm(ob.centre - oa.centre) <= opts.max_distance:
                group.append(b)
        if len(group) > 1:
            used.update(group)
            out.append(group)
    return out


def _tracks(observations, conflicts, opts) -> list[list[list[int]]]:
    def where(conflict):
        o = observations[conflict[0]]
        return o.stamp, o.centre

    tracks: list[list[list[int]]] = []
    for conflict in sorted(conflicts, key=lambda c: where(c)[0]):
        t, c = where(conflict)
        for track in tracks:
            lt, lc = where(track[-1])
            gap = t - lt
            if 0 <= gap <= opts.track_gap and np.linalg.norm(c - lc) <= (
                opts.max_distance + opts.max_speed * gap
            ):
                track.append(conflict)
                break
        else:
            tracks.append([conflict])
    return tracks


def _vote(observations, track, opts) -> tuple[str | None, dict]:
    best_fits = []
    choices = []
    for conflict in track:
        ranked = sorted(conflict, key=lambda i: observations[i].fit_residual)
        best, second = (observations[i] for i in ranked[:2])
        if not (np.isfinite(best.fit_residual) and np.isfinite(second.fit_residual)):
            choices.append(None)
            continue
        best_fits.append(best.fit_residual)
        clear = best.fit_residual <= (1 - opts.min_margin) * second.fit_residual
        choices.append((best.board, best.fit_residual) if clear else None)
    votes: dict[str, int] = defaultdict(int)
    if best_fits:
        typical = float(np.median(best_fits))
        for choice in choices:
            if choice is not None and choice[1] <= opts.occlusion * typical:
                votes[choice[0]] += 1
    total = sum(votes.values())
    if total < opts.min_votes:
        return None, dict(votes)
    board, count = max(votes.items(), key=lambda kv: kv[1])
    # A split vote means the models are not telling the boards apart here (alike
    # targets, or too far away); the noise would decide, so nothing is decided.
    if count < opts.min_share * total:
        return None, dict(votes)
    return board, dict(votes)
