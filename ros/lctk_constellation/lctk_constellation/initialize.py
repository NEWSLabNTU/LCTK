"""Initial guess for the joint solve: clock offsets, edge transforms, sensor poses.

1. Clock offsets per edge from the cross-correlation of board speed profiles. Speed
   does not depend on the unknown rotation between the sensors, so this works before
   any transform is known. A still board carries no timing information and leaves the
   offset at zero.
2. Edge transforms by Kabsch on time-aligned board centres, augmented with a point
   one normal-length in front of each centre so few placements still fix rotation,
   with RANSAC over samples to drop outliers. Hypotheses that put a sensor behind the
   board are discarded.
3. Sensor poses by walking a maximum-support spanning tree from the reference sensor.
"""

from __future__ import annotations

import heapq
from collections import defaultdict
from dataclasses import dataclass

import numpy as np

from . import geometry
from .observations import Sensor
from .tracks import CameraMeasurement, LidarMeasurement, Sample, Track, track_for

NORMAL_ARM_M = 0.3


@dataclass
class EdgeEstimate:
    a: str
    b: str
    t_a_b: np.ndarray  # pose of b in a
    inliers: int
    total: int


def _profile_at(
    track: Track, times: np.ndarray, offset: float, step: float
) -> np.ndarray:
    """Speed and arm-scaled turn rate at ``times + offset``; both independent of rotation."""
    grid, speed, turn = track.motion_profile(step)
    q = times + offset
    out = np.full(2 * len(times), np.nan)
    inside = (q >= grid[0]) & (q <= grid[-1])
    idx = np.clip(np.round((q - grid[0]) / step).astype(int), 0, len(grid) - 1)
    out[: len(times)][inside] = speed[idx[inside]]
    out[len(times) :][inside] = turn[idx[inside]] * NORMAL_ARM_M
    return out


def _centre_normal_series(
    track: Track, times: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """Board centre and sensor-facing normal of ``track`` at ``times`` (NaN where uncovered)."""
    c = track.centres()
    n = track.normals()
    ok = np.all(np.isfinite(c), axis=1) & np.all(np.isfinite(n), axis=1)
    out_c = np.full((len(times), 3), np.nan)
    out_n = np.full((len(times), 3), np.nan)
    if ok.sum() < 2:
        return out_c, out_n
    stamps = track.stamps[ok]
    valid = track.valid_at(times) & (times >= stamps[0]) & (times <= stamps[-1])
    for i in range(3):
        out_c[valid, i] = np.interp(times[valid], stamps, c[ok, i])
        out_n[valid, i] = np.interp(times[valid], stamps, n[ok, i])
    return out_c, out_n


def edge_offset(
    track_a: Track, track_b: Track, max_offset: float, step: float
) -> tuple[float, float]:
    """Offset ``d_b - d_a`` that best aligns the two board paths rigidly, and a confidence.

    For each candidate lag the two tracks are sampled at matching times and aligned with
    Kabsch (centres plus a point one normal-arm in front); the lag with the smallest
    residual wins. Unlike a speed correlation this uses the full shape of the path, so
    noisy camera depth does not wash the signal out. Confidence is the relative drop of
    the residual at the best lag against the median; a still board gives none.
    """
    start = max(track_a.span()[0], track_b.span()[0])
    end = min(track_a.span()[1], track_b.span()[1])
    if end - start < 4 * max_offset:
        return 0.0, 0.0
    times = np.arange(start + max_offset, end - max_offset, 2 * step)
    ca, na = _centre_normal_series(track_a, times)
    ok_a = np.all(np.isfinite(ca), axis=1)
    if ok_a.sum() < 20 or np.ptp(ca[ok_a], axis=0).max() < 0.3:
        return 0.0, 0.0
    lags = np.arange(-max_offset, max_offset + step / 4, step)
    costs = np.full(len(lags), np.inf)
    for i, lag in enumerate(lags):
        cb, nb = _centre_normal_series(track_b, times + lag)
        ok = ok_a & np.all(np.isfinite(cb), axis=1)
        if ok.sum() < 20:
            continue
        src = np.vstack([cb[ok], cb[ok] + NORMAL_ARM_M * nb[ok]])
        dst = np.vstack([ca[ok], ca[ok] + NORMAL_ARM_M * na[ok]])
        t = geometry.kabsch(src, dst)
        err = np.linalg.norm(geometry.transform_points(t, src) - dst, axis=1)
        costs[i] = float(np.median(err))
    finite = np.isfinite(costs)
    if finite.sum() < 3:
        return 0.0, 0.0
    best = int(np.argmin(costs))
    median = float(np.median(costs[finite]))
    confidence = max(0.0, 1.0 - costs[best] / median) if median > 0 else 0.0
    lag = float(lags[best])
    if 0 < best < len(lags) - 1 and np.all(np.isfinite(costs[best - 1 : best + 2])):
        y0, y1, y2 = costs[best - 1 : best + 2]
        denom = y0 - 2 * y1 + y2
        if denom > 0:
            lag += 0.5 * (y0 - y2) / denom * step
    if confidence < 0.05:
        return 0.0, 0.0
    return lag, confidence


def estimate_offsets(
    sensors: dict[str, Sensor],
    tracks: list[Track],
    reference: str,
    max_offset: float = 0.3,
    step: float = 0.02,
) -> dict[str, float]:
    """Per-sensor clock offsets relative to ``reference`` (PTP sensors stay at zero)."""
    edges: dict[tuple[str, str], list[tuple[float, float]]] = defaultdict(list)
    for i, ta in enumerate(tracks):
        for tb in tracks[i + 1 :]:
            if ta.board != tb.board or ta.sensor.name == tb.sensor.name:
                continue
            lag, corr = edge_offset(ta, tb, max_offset, step)
            if corr > 0:
                edges[(ta.sensor.name, tb.sensor.name)].append((lag, corr))
    offsets = {reference: 0.0}
    # Breadth-first over the strongest correlations.
    adjacency: dict[str, list[tuple[float, str, float]]] = defaultdict(list)
    for (a, b), values in edges.items():
        lag = float(np.average([v[0] for v in values], weights=[v[1] for v in values]))
        corr = max(v[1] for v in values)
        adjacency[a].append((corr, b, lag))
        adjacency[b].append((corr, a, -lag))
    heap = [(-c, reference, b, lag) for c, b, lag in adjacency[reference]]
    heapq.heapify(heap)
    while heap:
        _, src, dst, lag = heapq.heappop(heap)
        if dst in offsets:
            continue
        offsets[dst] = offsets[src] + lag
        for c, nxt, l2 in adjacency[dst]:
            if nxt not in offsets:
                heapq.heappush(heap, (-c, dst, nxt, l2))
    for name, sensor in sensors.items():
        if sensor.ptp and sensors[reference].ptp:
            offsets[name] = 0.0
        offsets.setdefault(name, 0.0)
    return offsets


def _centre_normal(track: Track, measurement) -> tuple[np.ndarray, np.ndarray] | None:
    if isinstance(measurement, LidarMeasurement):
        return measurement.centre, measurement.normal
    assert isinstance(measurement, CameraMeasurement)
    from .observations import CameraObservation

    obs = CameraObservation(
        track.sensor.name,
        0.0,
        track.board,
        measurement.pixels,
        measurement.board_points,
    )
    t = obs.board_pose(track.sensor.camera_matrix)
    if t is None:
        return None
    return t[:3, 3], geometry.orient_toward_origin(t[:3, 3], t[:3, 2])


def correspondences(
    tracks: list[Track],
    samples: list[Sample],
    a: str,
    b: str,
    offsets: dict[str, float],
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Time-aligned (centre, normal) pairs of sensors ``a`` and ``b``."""
    ca, na, cb, nb = [], [], [], []
    for s in samples:
        if a not in s.sensors or b not in s.sensors:
            continue
        ta = track_for(tracks, a, s.board, s.time, offsets.get(a, 0.0))
        tb = track_for(tracks, b, s.board, s.time, offsets.get(b, 0.0))
        if ta is None or tb is None:
            continue
        ma = _centre_normal(ta, ta.at(s.time + offsets.get(a, 0.0)))
        mb = _centre_normal(tb, tb.at(s.time + offsets.get(b, 0.0)))
        if ma is None or mb is None:
            continue
        ca.append(ma[0])
        na.append(ma[1])
        cb.append(mb[0])
        nb.append(mb[1])
    return np.asarray(ca), np.asarray(na), np.asarray(cb), np.asarray(nb)


def _augmented(c: np.ndarray, n: np.ndarray) -> np.ndarray:
    return np.vstack([c, c + NORMAL_ARM_M * n])


def _front_ok(t_a_b: np.ndarray, cb: np.ndarray, nb: np.ndarray) -> bool:
    """Sensor ``a`` must lie in front of the boards that ``b`` sees (same face)."""
    origin_a_in_b = geometry.invert(t_a_b)[:3, 3]
    facing = np.einsum("ij,ij->i", origin_a_in_b - cb, nb)
    return bool(np.mean(facing > 0) > 0.8)


def estimate_edge(
    ca,
    na,
    cb,
    nb,
    a: str,
    b: str,
    threshold: float = 0.08,
    iterations: int = 200,
    rng: np.random.Generator | None = None,
) -> EdgeEstimate | None:
    """``T_a_b`` from matched centres and normals, robust to outliers."""
    n = len(ca)
    if n < 1:
        return None
    rng = np.random.default_rng(0) if rng is None else rng
    src_all, dst_all = _augmented(cb, nb), _augmented(ca, na)
    best = None
    best_inliers = np.zeros(n, dtype=bool)
    minimal = min(n, 3)
    for _ in range(iterations if n > 3 else 1):
        pick = rng.choice(n, size=minimal, replace=False)
        idx = np.concatenate([pick, pick + n])
        t = geometry.kabsch(src_all[idx], dst_all[idx])
        err = np.linalg.norm(geometry.transform_points(t, cb) - ca, axis=1)
        err_n = np.linalg.norm(nb @ t[:3, :3].T - na, axis=1) * NORMAL_ARM_M
        inliers = (err < threshold) & (err_n < threshold)
        if inliers.sum() > best_inliers.sum():
            best_inliers, best = inliers, t
    if best is None or best_inliers.sum() == 0:
        return None
    idx = np.flatnonzero(best_inliers)
    t = geometry.kabsch(_augmented(cb[idx], nb[idx]), _augmented(ca[idx], na[idx]))
    if not _front_ok(t, cb[idx], nb[idx]) or not _front_ok(
        geometry.invert(t), ca[idx], na[idx]
    ):
        return None
    return EdgeEstimate(a, b, t, len(idx), n)


def estimate_edges(
    sensors: dict[str, Sensor],
    tracks: list[Track],
    samples: list[Sample],
    offsets: dict[str, float],
) -> list[EdgeEstimate]:
    """An estimate for every sensor pair that shares samples."""
    names = sorted(sensors)
    edges = []
    for i, a in enumerate(names):
        for b in names[i + 1 :]:
            ca, na, cb, nb = correspondences(tracks, samples, a, b, offsets)
            if len(ca) == 0:
                continue
            est = estimate_edge(ca, na, cb, nb, a, b)
            if est is not None:
                edges.append(est)
    return edges


def spanning_tree_poses(
    sensors: dict[str, Sensor],
    edges: list[EdgeEstimate],
    reference: str,
    reference_pose: np.ndarray | None = None,
) -> dict[str, np.ndarray]:
    """Sensor poses in the reference frame from the best-supported edges (Prim)."""
    poses = {reference: np.eye(4) if reference_pose is None else reference_pose}
    adjacency: dict[str, list[tuple[int, str, np.ndarray]]] = defaultdict(list)
    for e in edges:
        adjacency[e.a].append((e.inliers, e.b, e.t_a_b))
        adjacency[e.b].append((e.inliers, e.a, geometry.invert(e.t_a_b)))
    heap = [
        (-w, i, reference, dst, t) for i, (w, dst, t) in enumerate(adjacency[reference])
    ]
    heapq.heapify(heap)
    counter = len(heap)
    while heap:
        _, _, src, dst, t_src_dst = heapq.heappop(heap)
        if dst in poses:
            continue
        poses[dst] = poses[src] @ t_src_dst
        for w, nxt, t in adjacency[dst]:
            if nxt not in poses:
                counter += 1
                heapq.heappush(heap, (-w, counter, dst, nxt, t))
    missing = sorted(set(sensors) - set(poses))
    if missing:
        raise ValueError(
            f"sensors {missing} share no usable board samples with the rest of the graph; "
            "move the board through a region they see together with a connected sensor"
        )
    return poses


def align_offsets(
    sensors: dict[str, Sensor],
    tracks: list[Track],
    poses: dict[str, np.ndarray],
    offsets: dict[str, float],
    reference: str,
    max_offset: float = 0.3,
    step: float = 0.005,
) -> dict[str, float]:
    """Re-estimate clock offsets once sensor poses are known.

    With poses in hand, each sensor's board centres can be compared with an anchor
    sensor's centres in the reference frame as a function of lag. For a camera only the
    components across its viewing ray count: single-marker depth is noisy, the bearing
    is not. Anchors are the reference sensor, then sensors already re-estimated, so a
    sensor that never overlaps the reference is timed through a neighbour. The search is
    a grid over ``+-max_offset`` around the current value with a parabolic refinement.
    """

    def ref_series(track: Track, times: np.ndarray, offset: float):
        c, _ = _centre_normal_series(track, times + offset)
        pose = poses[track.sensor.name]
        return geometry.transform_points(pose, np.nan_to_num(c)) + np.where(
            np.isfinite(c), 0, np.nan
        )

    done = {reference: offsets.get(reference, 0.0)}
    pending = [n for n in sorted(sensors) if n != reference]
    while pending:
        progress = False
        for name in list(pending):
            if sensors[name].ptp and sensors[reference].ptp:
                done[name] = 0.0
                pending.remove(name)
                progress = True
                continue
            best_lag, best_support = None, 0
            for track in [t for t in tracks if t.sensor.name == name]:
                for anchor in [
                    t
                    for t in tracks
                    if t.sensor.name in done and t.board == track.board
                ]:
                    start = max(
                        track.span()[0] - offsets.get(name, 0.0),
                        anchor.span()[0] - done[anchor.sensor.name],
                    )
                    end = min(
                        track.span()[1] - offsets.get(name, 0.0),
                        anchor.span()[1] - done[anchor.sensor.name],
                    )
                    if end - start < 4 * max_offset:
                        continue
                    times = np.arange(start + max_offset, end - max_offset, 0.05)
                    ca = ref_series(anchor, times, done[anchor.sensor.name])
                    ok_a = np.all(np.isfinite(ca), axis=1)
                    if ok_a.sum() < 20 or np.ptp(ca[ok_a], axis=0).max() < 0.3:
                        continue
                    origin = poses[name][:3, 3]
                    lags = offsets.get(name, 0.0) + np.arange(
                        -max_offset, max_offset + step / 4, step
                    )
                    costs = np.full(len(lags), np.inf)
                    for i, lag in enumerate(lags):
                        cb = ref_series(track, times, lag)
                        ok = ok_a & np.all(np.isfinite(cb), axis=1)
                        if ok.sum() < 20:
                            continue
                        d = cb[ok] - ca[ok]
                        if track.kind == "camera":
                            ray = cb[ok] - origin
                            ray /= np.linalg.norm(ray, axis=1, keepdims=True)
                            d = d - np.einsum("ij,ij->i", d, ray)[:, None] * ray
                        costs[i] = float(np.median(np.linalg.norm(d, axis=1)))
                    if not np.isfinite(costs).any():
                        continue
                    k = int(np.argmin(costs))
                    lag = float(lags[k])
                    if 0 < k < len(lags) - 1 and np.all(
                        np.isfinite(costs[k - 1 : k + 2])
                    ):
                        y0, y1, y2 = costs[k - 1 : k + 2]
                        denom = y0 - 2 * y1 + y2
                        if denom > 0:
                            lag += 0.5 * (y0 - y2) / denom * step
                    support = int(np.isfinite(costs).sum() and ok_a.sum())
                    if support > best_support:
                        best_lag, best_support = lag, support
            if best_lag is not None:
                done[name] = best_lag
                pending.remove(name)
                progress = True
        if not progress:
            for name in pending:
                done[name] = offsets.get(name, 0.0)
            break
    return done
