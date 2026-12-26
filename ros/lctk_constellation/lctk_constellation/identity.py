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
    min_votes: int = (
        8  # a track needs this many clean votes (fewer can agree by chance)
    )
    min_share: float = 0.75  # and the winner this share of them
    cut_margin: int = 10  # conflicts either side of a track swap given to neither board
    camera_match_max_error: float = 0.08  # m/s median speed disagreement, at most
    camera_match_ratio: float = 0.6  # best match error over the runner-up's, at most


@dataclass
class IdentityReport:
    tracks: int = 0
    decided: int = 0
    ambiguous: int = 0
    dropped_claims: int = 0
    votes: dict = field(default_factory=dict)  # (sensor, track index) -> {board: votes}
    incidence_dropped: int = 0  # set by the solver's incidence filter


def resolve(
    observations: list[Observation],
    opts: IdentityOptions | None = None,
    sensors: dict | None = None,
) -> tuple[list[Observation], IdentityReport]:
    """Drop losing and undecidable LiDAR claims; everything else passes through.

    ``sensors`` (name -> Sensor) lets tracks that model fit cannot decide (equal-size
    boards) be matched to camera board tracks by their motion.
    """
    opts = IdentityOptions() if opts is None else opts
    cameras = _camera_motion(observations, sensors) if sensors else {}
    report = IdentityReport()
    by_sensor: dict[str, list[int]] = defaultdict(list)
    for i, o in enumerate(observations):
        if isinstance(o, LidarObservation):
            by_sensor[o.sensor].append(i)
    drop: set[int] = set()
    for sensor, idx in by_sensor.items():
        if len({observations[i].board for i in idx}) < 2:
            continue  # one target only: nothing to tell apart
        conflicts, unsafe = _conflicts(observations, idx, opts)
        drop.update(unsafe)
        for k, whole in enumerate(_tracks(observations, conflicts, opts)):
            for part, (winner, votes) in _decide(observations, whole, opts, cameras):
                report.tracks += 1
                report.votes[(sensor, k, len(report.votes))] = votes
                members = [i for conflict in part for i in conflict]
                if winner is None:
                    report.ambiguous += 1
                    drop.update(members)
                else:
                    report.decided += 1
                    drop.update(i for i in members if observations[i].board != winner)
    report.dropped_claims = len(drop)
    kept = [o for i, o in enumerate(observations) if i not in drop]
    return kept, report


def _conflicts(observations, idx, opts) -> tuple[list[list[int]], set[int]]:
    """Groups of claims by different targets on one cluster at one instant.

    Returns the conflicts and the claims that could not be grouped safely: where two
    clusters are so close that one target has two claims in reach, which claim
    belongs with which cannot be told, so neither cluster is labelled at that instant.
    """
    idx = sorted(idx, key=lambda i: observations[i].stamp)
    used: set[int] = set()
    unsafe: set[int] = set()
    out = []
    for a_pos, a in enumerate(idx):
        if a in used or a in unsafe:
            continue
        oa = observations[a]
        near = [a]
        for b in idx[a_pos + 1 :]:
            ob = observations[b]
            if ob.stamp - oa.stamp > opts.max_dt:
                break
            if (
                b not in used
                and np.linalg.norm(ob.centre - oa.centre) <= opts.max_distance
            ):
                near.append(b)
        boards = [observations[i].board for i in near]
        if len(boards) != len(set(boards)):
            unsafe.update(near)
            continue
        if len(near) > 1:
            used.update(near)
            out.append(near)
    return out, unsafe


def _tracks(observations, conflicts, opts) -> list[list[list[int]]]:
    def where(conflict):
        o = observations[conflict[0]]
        return o.stamp, o.centre

    tracks: list[list[list[int]]] = []
    for conflict in sorted(conflicts, key=lambda c: where(c)[0]):
        t, c = where(conflict)
        best, best_distance = None, np.inf
        for track in tracks:
            lt, lc = where(track[-1])
            gap = t - lt
            # Another conflict of the same instant is another board, never this track.
            if gap <= opts.max_dt / 2 or gap > opts.track_gap:
                continue
            distance = float(np.linalg.norm(c - lc))
            if (
                distance <= opts.max_distance + opts.max_speed * gap
                and distance < best_distance
            ):
                best, best_distance = track, distance
        if best is None:
            tracks.append([conflict])
        else:
            best.append(conflict)
    return tracks


def _decide(observations, track, opts, cameras, depth: int = 0) -> list:
    """Decide a track; split it where the vote changes hands (two boards' tracks
    linked where their paths crossed), and fall back to camera motion matching."""
    informative = _consistency(_choices(observations, track, opts)) >= opts.min_share
    if depth == 0 and informative and len(track) >= 2 * opts.min_votes:
        cuts = _cuts(observations, track, opts)
        if cuts:
            # The conflicts around a cut are where the swap happened; which board each
            # belongs to is not known well enough, so they are given to neither. The
            # rest falls into the stretches between cuts, each decided on its own.
            near = np.zeros(len(track), dtype=bool)
            for k in cuts:
                near[max(0, k - opts.cut_margin) : k + opts.cut_margin] = True
            segment = np.searchsorted(
                np.asarray(cuts), np.arange(len(track)), side="right"
            )
            parts = []
            dropped = [c for c, n in zip(track, near) if n]
            if dropped:
                parts.append((dropped, (None, {"near_swap": len(dropped)})))
            for seg in range(len(cuts) + 1):
                stretch = [
                    c for c, n, g in zip(track, near, segment) if not n and g == seg
                ]
                if stretch:
                    parts += _decide(observations, stretch, opts, cameras, depth + 1)
            return parts
    # No swap inside: the whole track is one board.
    winner, votes = _vote(observations, track, opts)
    if winner is not None:
        return [(track, (winner, votes))]
    matched = _match_cameras(observations, track, cameras, opts)
    if matched is not None:
        return [(track, (matched, {**votes, "camera_motion": matched}))]
    return [(track, (None, votes))]


def _choices(observations, track, opts) -> list:
    out = []
    for conflict in track:
        ranked = sorted(conflict, key=lambda i: observations[i].fit_residual)
        best, second = (observations[i] for i in ranked[:2])
        clear = (
            np.isfinite(best.fit_residual)
            and np.isfinite(second.fit_residual)
            and best.fit_residual <= (1 - opts.min_margin) * second.fit_residual
        )
        out.append(best.board if clear else None)
    return out


def _consistency(choices, half_window: int = 5) -> float:
    """Mean share of the local majority among clean votes.

    Near 1 when the fit tells the boards apart (even across a swap); near 0.5 when the
    "clean" votes are fit noise between targets that fit alike.
    """
    shares = []
    for i in range(len(choices)):
        window = [
            c for c in choices[max(0, i - half_window) : i + half_window + 1] if c
        ]
        if len(window) >= 3:
            shares.append(max(window.count(b) for b in set(window)) / len(window))
    return float(np.mean(shares)) if shares else 0.0


def _cuts(observations, track, opts, half_window: int = 5) -> list[int]:
    """Where the track's winning board changes hands: track swaps at crossings.

    The majority of clean votes within ``half_window`` conflicts either side is taken
    at every conflict; the track is cut wherever that majority changes and the new
    majority holds for at least three windows' worth of conflicts.
    """
    choices = _choices(observations, track, opts)
    local = []
    for i in range(len(choices)):
        window = [
            c for c in choices[max(0, i - half_window) : i + half_window + 1] if c
        ]
        local.append(max(set(window), key=window.count) if window else None)
    runs: list[tuple[int, str | None]] = []
    for i, board in enumerate(local):
        if board is None:
            continue
        if not runs or runs[-1][1] != board:
            runs.append((i, board))
    cuts = []
    for k in range(1, len(runs)):
        start, end = runs[k][0], runs[k + 1][0] if k + 1 < len(runs) else len(track)
        # A short flicker of the local majority is occlusion noise, not a swap.
        if end - start >= max(opts.min_votes, 3 * half_window):
            cuts.append(start)
    return cuts


def _motion_profile(times: np.ndarray, centres: np.ndarray, normals: np.ndarray, grid):
    """Speed and turn rate on ``grid``: invariant to the frame they were measured in."""
    if len(times) < 5 or grid[-1] <= grid[0]:
        return None
    c = np.stack([np.interp(grid, times, centres[:, k]) for k in range(3)], 1)
    n = np.stack([np.interp(grid, times, normals[:, k]) for k in range(3)], 1)
    n /= np.linalg.norm(n, axis=1, keepdims=True)
    dt = np.diff(grid)
    speed = np.linalg.norm(np.diff(c, axis=0), axis=1) / dt
    turn = np.arccos(np.clip(np.sum(n[1:] * n[:-1], axis=1), -1, 1)) / dt
    return speed, turn


def _camera_motion(observations, sensors) -> dict:
    """Board centre and normal over time from every camera, keyed by board."""
    from .observations import CameraObservation

    per: dict[str, list] = defaultdict(list)
    for o in observations:
        if isinstance(o, CameraObservation):
            sensor = sensors.get(o.sensor)
            if sensor is None or sensor.camera_matrix is None:
                continue
            pose = o.board_pose(sensor.camera_matrix)
            if pose is not None:
                per[o.board].append((o.stamp, pose[:3, 3], pose[:3, 2]))
    out = {}
    for board, items in per.items():
        items.sort(key=lambda x: x[0])
        out[board] = (
            np.array([x[0] for x in items]),
            np.array([x[1] for x in items]),
            np.array([x[2] for x in items]),
        )
    return out


def _match_cameras(observations, track, cameras, opts, step: float = 0.5) -> str | None:
    """The board whose camera-seen motion matches this LiDAR track's motion.

    Speed and turn rate do not depend on the sensor frame, so no extrinsic estimate is
    needed. The best board must fit clearly better than the runner-up; otherwise the
    track stays undecided.
    """
    candidates = {observations[i].board for conflict in track for i in conflict}
    first = [observations[c[0]] for c in track]
    times = np.array([o.stamp for o in first])
    if len(times) < 10:
        return None
    centres = np.array([o.centre for o in first])
    normals = np.array([o.normal for o in first])
    errors = {}
    for board in candidates & set(cameras):
        ct, cc, cn = cameras[board]
        lo, hi = max(times[0], ct[0]), min(times[-1], ct[-1])
        if hi - lo < 2.0:
            continue
        grid = np.arange(lo, hi, step)
        a = _motion_profile(times, centres, normals, grid)
        b = _motion_profile(ct, cc, cn, grid)
        if a is None or b is None:
            continue
        errors[board] = float(
            np.median(np.abs(a[0] - b[0])) + 0.2 * np.median(np.abs(a[1] - b[1]))
        )
    if not errors:
        return None
    ranked = sorted(errors.items(), key=lambda kv: kv[1])
    # A wrong label poisons the solve; an unlabelled track only loses samples. So the
    # match must agree in absolute terms and beat the runner-up by a wide margin.
    if ranked[0][1] > opts.camera_match_max_error:
        return None
    if len(ranked) > 1 and ranked[0][1] > opts.camera_match_ratio * ranked[1][1]:
        return None
    return ranked[0][0]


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
