"""The joint solve: every sensor pose and clock offset from all board samples at once.

Unknowns
    - pose of every sensor in the reference frame (the reference sensor is fixed),
    - clock offset of every sensor (reference fixed at zero; prior per sensor, tight for
      PTP),
    - pose of the board at every sample.

Residuals, each divided by its noise scale and passed through a robust loss
    - LiDAR: board centre (3) and sensor-facing normal (3) in the LiDAR frame,
    - camera: reprojection of every detected corner (2 per corner, pixels),
    - clock-offset priors, and a weak prior on board in-plane rotation for samples no
      camera sees (a LiDAR cannot observe it).

A sensor's measurement for a sample is read from its track at ``t + offset``, so the
offsets are estimated through the residuals, not fixed in advance. Residuals are
evaluated in vectorised groups (one per track) and the Jacobian by sparse finite
differences.
"""

from __future__ import annotations

import dataclasses
from collections import defaultdict
from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import diags, lil_matrix
from scipy.spatial.transform import Rotation

from . import geometry, identity
from .initialize import (
    align_offsets,
    estimate_edges,
    estimate_offsets,
    spanning_tree_poses,
)
from .observations import CameraObservation, LidarObservation, Observation, Sensor
from .tracks import (
    CameraMeasurement,
    Sample,
    Track,
    build_samples,
    build_tracks,
    track_for,
)


@dataclass
class SolveOptions:
    reference: str | None = None
    reference_pose: np.ndarray | None = None
    max_gap: float = 0.3
    sample_step: float = 0.1
    # How LiDAR detections are weighted (#152):
    # - "estimated": each LiDAR gets its own noise, measured from its residuals after a
    #   first pass and anisotropic in the plate: across the scan rings, along them and
    #   in depth for the centre, and the tilt of the normal across and along the rings.
    #   A sparse spinning LiDAR is wrong mostly across its rings, and differently from a
    #   dense one, so neither one isotropic sigma nor one sigma for all sensors fits.
    # - "detector": the covariance lidar_board_detector reported, when every detection
    #   of a track carries one. Its ICP covariance has no edge term, so for a solid
    #   plate it calls the in-plane centre unconstrained (sigmas of metres), which
    #   discards what the edges do constrain.
    # - "isotropic": sigma_centre and sigma_normal, the same for every LiDAR.
    lidar_noise: str = "estimated"
    sigma_centre: float = 0.02
    sigma_normal: float = 0.03
    # "detector" only: the floors keep a near-singular ICP covariance (a well-fitted
    # direction reported as exact) from dominating the solve.
    covariance_scale: float = 1.0
    sigma_centre_floor: float = 0.005
    sigma_normal_floor: float = 0.005
    # "estimated" only: lower bounds on the measured sigmas, so a sensor whose
    # residuals happen to be tiny is not trusted without limit.
    min_sigma_centre: float = 0.002
    min_sigma_normal: float = 0.002
    min_sigma_pixel: float = 0.1
    # Measure-and-re-solve passes. One is enough: a second moved no result in simulation
    # or on the rendered scene, and each pass costs a full solve.
    noise_passes: int = 1
    # Camera corner noise in pixels. Under "estimated" each camera's own is measured
    # from its residuals too, starting from this value.
    sigma_pixel: float = 1.0
    offset_prior: float = 0.2
    offset_prior_ptp: float = 0.002
    max_offset: float = 0.3
    max_speed: float = 0.6
    # Detections seen more obliquely than this are dropped: a grazing LiDAR return
    # smears the plate and grazing corners are poorly localised.
    max_incidence_deg: float = 70.0
    bin_position: float = 0.05
    bin_angle_deg: float = 5.0
    max_per_bin: int = 2
    outlier_sigma: float = 5.0
    loss: str = "soft_l1"
    f_scale: float = 2.0
    estimate_offsets: bool = True
    initial_offsets: dict | None = None
    max_nfev: int = 150
    offset_margin: float = 0.05
    offset_passes: int = 2
    smooth_window: float = 0.5


@dataclass
class BlockResidual:
    sample: int
    sensor: str
    board: str
    time: float
    rms: float  # in noise units


@dataclass
class Solution:
    reference: str
    poses: dict[str, np.ndarray]
    offsets: dict[str, float]
    sigma_rotation_deg: dict[str, float]
    sigma_translation_m: dict[str, float]
    samples: list[Sample]
    board_poses: list[np.ndarray]
    blocks: list[BlockResidual]
    edges_initial: dict[tuple[str, str], np.ndarray]
    rejected_blocks: int
    cost: float
    stats: dict = field(default_factory=dict)
    # 1-sigma clock offset relative to the reference (s); see _covariance.
    sigma_offset_s: dict[str, float] = field(default_factory=dict)

    def transform(self, a: str, b: str) -> np.ndarray:
        """``T_a_b``: pose of sensor ``b`` in sensor ``a``."""
        return geometry.invert(self.poses[a]) @ self.poses[b]


def _front_normal_in_board(tracks: list[Track]) -> np.ndarray:
    """Which board axis faces the observers: decided by the cameras, else +z."""
    votes = 0
    for track in tracks:
        if track.kind != "camera":
            continue
        for obs in track.observations[:: max(1, len(track.observations) // 20)]:
            t = obs.board_pose(track.sensor.camera_matrix)
            if t is not None:
                votes += 1 if np.dot(t[:3, 2], -t[:3, 3]) > 0 else -1
    return np.array([0.0, 0.0, -1.0 if votes < 0 else 1.0])


def _board_pose_from(
    sensor: Sensor, pose_ref_s: np.ndarray, measurement, front: np.ndarray
) -> np.ndarray | None:
    if isinstance(measurement, CameraMeasurement):
        obs = CameraObservation(
            sensor.name, 0.0, "", measurement.pixels, measurement.board_points
        )
        t = obs.board_pose(sensor.camera_matrix)
        return None if t is None else pose_ref_s @ t
    centre = geometry.transform_points(pose_ref_s, measurement.centre[None])[0]
    normal = pose_ref_s[:3, :3] @ measurement.normal
    z = normal if front[2] > 0 else -normal
    return geometry.pose(geometry.frame_from_normal(z), centre)


def _thin(
    samples: list[Sample], board_poses: list[np.ndarray], opts: SolveOptions
) -> list[int]:
    """Keep at most ``max_per_bin`` samples per (board, sensor set, position, orientation) bin."""
    bins: dict[tuple, list[int]] = defaultdict(list)
    for i, (s, t) in enumerate(zip(samples, board_poses)):
        pos = tuple(np.round(t[:3, 3] / opts.bin_position).astype(int))
        ang = tuple(
            np.round(np.degrees(geometry.to_vector(t)[:3]) / opts.bin_angle_deg).astype(
                int
            )
        )
        bins[(s.board, s.sensors, pos, ang)].append(i)
    keep = []
    for idx in bins.values():
        if len(idx) <= opts.max_per_bin:
            keep.extend(idx)
        else:
            keep.extend(
                idx[int(np.rint(k))]
                for k in np.linspace(0, len(idx) - 1, opts.max_per_bin)
            )
    return sorted(keep)


@dataclass
class _Group:
    """All blocks one track contributes: vectorised together."""

    track: Track
    sensor: str
    samples: np.ndarray  # sample indices
    times: np.ndarray  # reference times
    rows: np.ndarray  # first residual row per block
    width: int  # residual rows per block
    active: np.ndarray  # bool per block


class _Problem:
    def __init__(
        self,
        sensors,
        tracks,
        samples,
        init_poses,
        init_offsets,
        init_boards,
        front,
        opts,
        reference,
        fixed: bool = False,
    ):
        self.sensors = sensors
        self.samples = samples
        self.opts = opts
        self.reference = reference
        self.front = front
        self.fixed_poses = {n: init_poses[n] for n in sensors} if fixed else {}
        self.fixed_offsets = (
            {n: init_offsets.get(n, 0.0) for n in sensors} if fixed else {}
        )
        self.free = [] if fixed else [n for n in sorted(sensors) if n != reference]
        self.index = {n: i for i, n in enumerate(self.free)}
        self.n_free = len(self.free)
        self.n_boards = len(samples)
        self.ref_pose = init_poses[reference]
        self.x0 = np.concatenate(
            [
                np.concatenate([geometry.to_vector(init_poses[n]) for n in self.free])
                if self.free
                else np.zeros(0),
                np.array([init_offsets.get(n, 0.0) for n in self.free]),
                np.concatenate([geometry.to_vector(t) for t in init_boards]),
            ]
        )
        self.camera_seen = np.array(
            [any(sensors[n].kind == "camera" for n in s.sensors) for s in samples]
        )
        self.board_prior = np.array([geometry.to_vector(t)[:3] for t in init_boards])

        per_track: dict[int, list[tuple[int, float]]] = defaultdict(list)
        track_ids = {id(t): t for t in tracks}
        for i, s in enumerate(samples):
            for name in s.sensors:
                track = track_for(
                    tracks, name, s.board, s.time, init_offsets.get(name, 0.0)
                )
                if track is not None:
                    per_track[id(track)].append((i, s.time))
        if opts.lidar_noise not in ("estimated", "detector", "isotropic"):
            raise ValueError(
                f"lidar_noise must be 'estimated', 'detector' or 'isotropic', "
                f"got {opts.lidar_noise!r}"
            )
        # Measured noise per sensor (see _estimate_noise); empty until the first pass.
        self.lidar_sigmas: dict[str, np.ndarray] = {}
        self.lidar_range: dict[str, float] = {}
        self.pixel_sigma: dict[str, float] = {}
        if opts.lidar_noise == "detector":
            for track in track_ids.values():
                _add_whitening(track, opts)
        row = 0
        self.groups: list[_Group] = []
        for key, items in per_track.items():
            track = track_ids[key]
            width = (
                6 if track.kind == "lidar" else 2 * len(track.arrays()["board_points"])
            )
            k = len(items)
            times = np.array([t for _, t in items])
            # Validity is decided once, with a margin, and never re-evaluated: a block that
            # dropped out as an offset moved would lower the cost by losing data, which
            # biases offsets toward shrinking the overlap.
            off = init_offsets.get(track.sensor.name, 0.0)
            margin = opts.offset_margin
            active = (
                track.valid_at(times + off)
                & track.valid_at(times + off - margin)
                & track.valid_at(times + off + margin)
            )
            self.groups.append(
                _Group(
                    track,
                    track.sensor.name,
                    np.array([i for i, _ in items]),
                    times,
                    row + width * np.arange(k),
                    width,
                    active,
                )
            )
            row += width * k
        self.prior_samples = np.flatnonzero(~self.camera_seen)
        self.prior_row = row
        row += 3 * len(self.prior_samples)
        self.offset_row = row
        row += self.n_free
        self.m = row

    def unpack(self, x):
        n = self.n_free
        rot = {self.reference: self.ref_pose[:3, :3]}
        trans = {self.reference: self.ref_pose[:3, 3]}
        offsets = {self.reference: 0.0}
        for name, p in self.fixed_poses.items():
            rot[name], trans[name] = p[:3, :3], p[:3, 3]
            offsets[name] = self.fixed_offsets[name]
        for name, i in self.index.items():
            v = x[6 * i : 6 * i + 6]
            rot[name] = Rotation.from_rotvec(v[:3]).as_matrix()
            trans[name] = v[3:6]
            offsets[name] = float(x[6 * n + i])
        boards = x[7 * n :].reshape(-1, 6)
        return rot, trans, offsets, boards

    def poses(self, x):
        rot, trans, offsets, boards = self.unpack(x)
        poses = {name: geometry.pose(rot[name], trans[name]) for name in rot}
        board_poses = [geometry.from_vector(b) for b in boards]
        return poses, offsets, board_poses

    def _group_residuals(
        self, g: _Group, rot, trans, offsets, board_rot, board_t, raw: bool = False
    ):
        """Whitened residuals of one group, one row per block.

        With ``raw``, the unweighted errors instead, for measuring noise: a LiDAR's as
        (components, range) in its ring basis (see _lidar_components), a camera's in
        pixels. Rows of inactive blocks are zero.
        """
        rs, ts = rot[g.sensor], trans[g.sensor]
        tq = g.times + offsets[g.sensor]
        valid = g.active
        r_sb = np.einsum("ji,kjl->kil", rs, board_rot[g.samples])
        t_sb = (board_t[g.samples] - ts) @ rs
        if g.track.kind == "lidar":
            c = g.track.interp("centre", tq)
            n = g.track.interp("normal", tq)
            n /= np.linalg.norm(n, axis=1, keepdims=True)
            pred_n = r_sb @ self.front
            arr = g.track.arrays()
            sig = self.lidar_sigmas.get(g.sensor)
            if raw:
                comps, rng = _lidar_components(t_sb - c, pred_n - n, c, n)
                comps[~valid] = 0.0
                return comps, rng
            if sig is not None:
                comps, rng = _lidar_components(t_sb - c, pred_n - n, c, n)
                scale = _range_scale(rng, self.lidar_range[g.sensor])
                r = comps / _lidar_sigma_rows(sig, scale)
            elif "w_centre" in arr:
                wc = g.track.interp("w_centre", tq)
                wn = g.track.interp("w_normal", tq)
                r = np.hstack(
                    [
                        np.einsum("kij,kj->ki", wc, t_sb - c),
                        np.einsum("kij,kj->ki", wn, pred_n - n),
                    ]
                )
            else:
                r = np.hstack(
                    [
                        (t_sb - c) / self.opts.sigma_centre,
                        (pred_n - n) / self.opts.sigma_normal,
                    ]
                )
        else:
            pts = g.track.arrays()["board_points"]
            cam = np.einsum("kij,pj->kpi", r_sb, pts) + t_sb[:, None, :]
            k = g.track.sensor.camera_matrix
            z = np.maximum(cam[..., 2], 1e-3)
            uv = np.stack(
                [
                    k[0, 0] * cam[..., 0] / z + k[0, 2],
                    k[1, 1] * cam[..., 1] / z + k[1, 2],
                ],
                axis=-1,
            )
            meas = g.track.interp("pixels", tq)
            if raw:
                r = (uv - meas).reshape(len(tq), -1)
                r[~valid] = 0.0
                return r
            sigma = self.pixel_sigma.get(g.sensor, self.opts.sigma_pixel)
            r = ((uv - meas) / sigma).reshape(len(tq), -1)
        r[~valid] = 0.0
        return r

    def residuals(self, x):
        rot, trans, offsets, boards = self.unpack(x)
        board_rot = Rotation.from_rotvec(boards[:, :3]).as_matrix()
        board_t = boards[:, 3:]
        out = np.empty(self.m)
        for g in self.groups:
            r = self._group_residuals(g, rot, trans, offsets, board_rot, board_t)
            out[g.rows[0] : g.rows[0] + r.size] = r.ravel()
        if len(self.prior_samples):
            out[self.prior_row : self.offset_row] = (
                (boards[self.prior_samples, :3] - self.board_prior[self.prior_samples])
                / 10.0
            ).ravel()
        for name, i in self.index.items():
            sigma = (
                self.opts.offset_prior_ptp
                if self.sensors[name].ptp
                else self.opts.offset_prior
            )
            out[self.offset_row + i] = offsets[name] / sigma
        return out

    def block_rms(self, x) -> list[tuple[_Group, np.ndarray]]:
        rot, trans, offsets, boards = self.unpack(x)
        board_rot = Rotation.from_rotvec(boards[:, :3]).as_matrix()
        out = []
        for g in self.groups:
            r = self._group_residuals(g, rot, trans, offsets, board_rot, boards[:, 3:])
            out.append((g, np.sqrt(np.mean(r**2, axis=1))))
        return out

    def sparsity(self):
        n = len(self.x0)
        sp = lil_matrix((self.m, n), dtype=int)
        base = 7 * self.n_free
        for g in self.groups:
            free = g.sensor in self.index
            k = self.index.get(g.sensor)
            for b, r in zip(g.samples, g.rows):
                sp[r : r + g.width, base + 6 * b : base + 6 * b + 6] = 1
                if free:
                    sp[r : r + g.width, 6 * k : 6 * k + 6] = 1
                    sp[r : r + g.width, 6 * self.n_free + k] = 1
        for j, b in enumerate(self.prior_samples):
            r = self.prior_row + 3 * j
            sp[r : r + 3, base + 6 * b : base + 6 * b + 3] = 1
        for i in self.index.values():
            sp[self.offset_row + i, 6 * self.n_free + i] = 1
        return sp.tocsr()


def _lidar_components(d_centre, d_normal, centre, normal):
    """Centre and normal errors in each detection's ring basis, and its range.

    The basis is ``a`` (in the plate, across the scan rings: the sensor's elevation
    direction at the centre, projected into the plate), ``b = n x a`` (in the plate,
    along the rings) and ``n`` (the plate normal). Columns: centre along a, b, n, then
    the normal's error along a and b (its tilt across and along the rings) and along n,
    which is second order and weighted like the b tilt. Sensor z is taken as up, which
    holds for spinning LiDARs and for raster ones whose rows are horizontal.
    """
    rng = np.linalg.norm(centre, axis=1)
    ray = centre / np.maximum(rng, 1e-9)[:, None]
    up = np.array([0.0, 0.0, 1.0])
    e = up - ray * ray[:, 2:3]
    a = e - normal * np.einsum("ki,ki->k", normal, e)[:, None]
    norm = np.linalg.norm(a, axis=1)
    # A plate seen straight down (normal along the elevation direction) has no across
    # direction in it; any in-plane axis will do there.
    flat = norm < 1e-6
    if flat.any():
        alt = np.cross(normal[flat], np.array([1.0, 0.0, 0.0]))
        a[flat] = alt
        norm[flat] = np.linalg.norm(alt, axis=1)
    a /= norm[:, None]
    b = np.cross(normal, a)
    comps = np.column_stack(
        [
            np.einsum("ki,ki->k", a, d_centre),
            np.einsum("ki,ki->k", b, d_centre),
            np.einsum("ki,ki->k", normal, d_centre),
            np.einsum("ki,ki->k", a, d_normal),
            np.einsum("ki,ki->k", b, d_normal),
            np.einsum("ki,ki->k", normal, d_normal),
        ]
    )
    return comps, rng


def _range_scale(rng: np.ndarray, reference_range: float) -> np.ndarray:
    """In-plane centre noise grows with range: rings and beams spread apart."""
    return np.maximum(rng, 0.5) / max(reference_range, 0.5)


def _lidar_sigma_rows(sig: np.ndarray, scale: np.ndarray) -> np.ndarray:
    """Per-block sigmas for the six components of :func:`_lidar_components`.

    ``sig`` holds (across, along, depth, tilt across, tilt along); the in-plane centre
    sigmas scale with range, depth and tilt do not.
    """
    k = len(scale)
    return np.column_stack(
        [
            sig[0] * scale,
            sig[1] * scale,
            np.full(k, sig[2]),
            np.full(k, sig[3]),
            np.full(k, sig[4]),
            np.full(k, sig[4]),
        ]
    )


def _robust_rms(values: np.ndarray, times: np.ndarray, window: float = 2.0) -> float:
    """RMS that ignores bad stretches: the median over ``window``-second spans of each
    span's RMS.

    Bad detections come in stretches (a knocked sensor, a wrong cluster tracked for a
    while), and spread over the whole session they would raise a pointwise estimate as
    much as scattered outliers would. A span median is unmoved while most of the time is
    good. Not centred: a bias that persists is error the noise model has to cover. With
    too few spans, falls back to 1.4826 x the median absolute value.
    """
    if not values.size:
        return 0.0
    spans = np.floor((times - times.min()) / window).astype(int)
    rms = [
        float(np.sqrt(np.mean(values[spans == s] ** 2)))
        for s in np.unique(spans)
        if np.count_nonzero(spans == s) >= 3
    ]
    if len(rms) < 5:
        return float(1.4826 * np.median(np.abs(values)))
    return float(np.median(rms))


def _estimate_noise(problem: _Problem, x) -> None:
    """Measure each sensor's noise from its residuals at ``x`` and store it (#152)."""
    rot, trans, offsets, boards = problem.unpack(x)
    board_rot = Rotation.from_rotvec(boards[:, :3]).as_matrix()
    lidar: dict[str, list] = defaultdict(list)
    pixels: dict[str, list] = defaultdict(list)
    for g in problem.groups:
        if not g.active.any():
            continue
        out = problem._group_residuals(
            g, rot, trans, offsets, board_rot, boards[:, 3:], raw=True
        )
        times = g.times[g.active]
        if g.track.kind == "lidar":
            comps, rng = out
            lidar[g.sensor].append((comps[g.active], rng[g.active], times))
        else:
            px = out[g.active]
            pixels[g.sensor].append((px.ravel(), np.repeat(times, px.shape[1])))
    opts = problem.opts
    for name, parts in lidar.items():
        comps = np.vstack([c for c, _, _ in parts])
        rng = np.concatenate([r for _, r, _ in parts])
        times = np.concatenate([s for _, _, s in parts])
        reference_range = float(np.median(rng))
        scale = _range_scale(rng, reference_range)
        sig = np.array(
            [
                _robust_rms(comps[:, 0] / scale, times),
                _robust_rms(comps[:, 1] / scale, times),
                _robust_rms(comps[:, 2], times),
                _robust_rms(comps[:, 3], times),
                _robust_rms(comps[:, 4], times),
            ]
        )
        floors = np.array([opts.min_sigma_centre] * 3 + [opts.min_sigma_normal] * 2)
        problem.lidar_sigmas[name] = np.maximum(sig, floors)
        problem.lidar_range[name] = reference_range
    for name, parts in pixels.items():
        values = np.concatenate([v for v, _ in parts])
        times = np.concatenate([s for _, s in parts])
        problem.pixel_sigma[name] = max(
            _robust_rms(values, times), opts.min_sigma_pixel
        )


def _correlation_inflation(problem: _Problem, x, max_lag: float = 10.0) -> dict:
    """Per-sensor variance inflation from the time correlation of its residuals.

    Treating every block as independent overstates the information whenever errors
    persist: track smoothing shares detections between neighbouring samples, and a
    sparse LiDAR's ring bias changes only as the board moves across rings, which takes
    seconds. For residual autocorrelation rho(dt), the variance of a mean over blocks at
    times t_i grows by mean_i(sum_j rho(t_i - t_j)); that is the inflation returned. rho
    is measured per sensor in lags of ``sample_step`` and cut at its first non-positive
    lag, so noise in the tail does not add up.

    The result is never below the number of samples one smoothing window spans: the
    smoothing correlation is known, and the per-sample board poses absorb part of it,
    so the residuals understate it.
    """
    rot, trans, offsets, boards = problem.unpack(x)
    board_rot = Rotation.from_rotvec(boards[:, :3]).as_matrix()
    step = problem.opts.sample_step
    n_lags = int(np.ceil(max_lag / step)) + 1
    series: dict[str, list] = defaultdict(list)
    for g in problem.groups:
        if not g.active.any():
            continue
        r = problem._group_residuals(g, rot, trans, offsets, board_rot, boards[:, 3:])
        times = g.times[g.active]
        order = np.argsort(times)
        series[g.sensor].append((times[order], r[g.active][order]))
    floor = max(1.0, problem.opts.smooth_window / step)
    inflation = {}
    for name, parts in series.items():
        num = np.zeros(n_lags)
        counts = np.zeros(n_lags)
        den = 0.0
        lag_bins = []  # the lag bin of every pair of blocks closer than max_lag
        for times, r in parts:
            den += float(np.sum(r * r))
            for d in range(1, len(times)):
                lag = times[d:] - times[:-d]
                close = lag < max_lag
                if not close.any():
                    break
                bins = np.rint(lag[close] / step).astype(int)
                np.add.at(num, bins, np.einsum("ki,ki->k", r[d:][close], r[:-d][close]))
                np.add.at(counts, bins, 1)
                lag_bins.append(bins)
        blocks = sum(len(times) for times, _ in parts)
        if den <= 0:
            inflation[name] = floor
            continue
        # Correlation per lag: mean product of two blocks over the mean square of one.
        rho = (num / np.maximum(counts, 1)) / (den / blocks)
        rho[0] = 1.0
        cut = np.flatnonzero((rho[1:] <= 0) | (counts[1:] == 0))
        rho[(cut[0] + 1) if cut.size else n_lags :] = 0.0
        # Each block with itself, plus every close pair in both orders.
        total = blocks + 2.0 * sum(float(np.sum(rho[bins])) for bins in lag_bins)
        inflation[name] = max(total / blocks, floor)
    return inflation


def _covariance(
    problem: _Problem, x, jac, cost: float, inflation: dict
) -> tuple[dict, dict, dict]:
    """Per-sensor 1-sigma rotation (deg), translation (m) and clock offset (s).

    Boards are marginalised (Schur complement); so are the other sensors' poses and
    offsets, so the offset sigma includes what the offset trades against (mostly
    translation along the walking direction). It is relative to the reference clock.
    Each sensor's residual rows are down-weighted by its ``inflation`` (see
    :func:`_correlation_inflation`), since correlated blocks carry less information
    than independent ones.
    """
    rot, trans = {problem.reference: 0.0}, {problem.reference: 0.0}
    off = {problem.reference: 0.0}
    if problem.n_free == 0:
        return rot, trans, off
    weights = np.ones(problem.m)
    for g in problem.groups:
        start = g.rows[0]
        weights[start : start + g.width * len(g.samples)] = 1.0 / np.sqrt(
            inflation.get(g.sensor, 1.0)
        )
    j = (diags(weights) @ jac).tocsc()
    h = (j.T @ j).tocsr()
    m = 7 * problem.n_free
    inactive = sum(int((~g.active).sum()) * g.width for g in problem.groups)
    dof = max(problem.m - inactive - len(problem.x0), 1)
    s2 = max(2 * cost / dof, 1e-12)
    h_ss = h[:m, :m].toarray()
    h_sb = h[:m, m:].toarray()
    schur = h_ss.copy()
    for k in range(problem.n_boards):
        sl = slice(m + 6 * k, m + 6 * k + 6)
        blk = h[sl, sl].toarray()
        cols = h_sb[:, 6 * k : 6 * k + 6]
        schur -= cols @ np.linalg.pinv(blk) @ cols.T
    cov = np.linalg.pinv(schur) * s2
    for name, i in problem.index.items():
        c = cov[6 * i : 6 * i + 6, 6 * i : 6 * i + 6].copy()
        # The parameters are absolute rotation vectors. A step d(phi) rotates the estimate
        # by the small angle J_r(phi) d(phi), so map the covariance through the right
        # Jacobian: the sigma is then an angle, not a rotation-vector spread, which far
        # from identity is inflated by up to pi/2.
        jr = _right_jacobian(x[6 * i : 6 * i + 3])
        c[:3, :3] = jr @ c[:3, :3] @ jr.T
        rot[name] = float(np.degrees(np.sqrt(max(np.trace(c[:3, :3]), 0.0))))
        trans[name] = float(np.sqrt(max(np.trace(c[3:, 3:]), 0.0)))
        k = 6 * problem.n_free + i
        off[name] = float(np.sqrt(max(cov[k, k], 0.0)))
    return rot, trans, off


def _whitening(cov: np.ndarray, scale: float, floor: float) -> np.ndarray:
    """Inverse Cholesky factors ``W`` with ``W (scale*cov + floor^2 I) W^T = I``."""
    full = scale * cov + floor**2 * np.eye(3)
    return np.linalg.inv(np.linalg.cholesky(full))


def _add_whitening(track: Track, opts: SolveOptions) -> None:
    arr = track.arrays()
    if track.kind != "lidar" or "centre_cov" not in arr or "w_centre" in arr:
        return
    arr["w_centre"] = _whitening(
        arr["centre_cov"], opts.covariance_scale, opts.sigma_centre_floor
    )
    arr["w_normal"] = _whitening(
        arr["normal_cov"], opts.covariance_scale, opts.sigma_normal_floor
    )


def _right_jacobian(phi: np.ndarray) -> np.ndarray:
    """Right Jacobian of SO(3): exp(phi + d) ~= exp(phi) exp(J_r(phi) d)."""
    theta = float(np.linalg.norm(phi))
    k = np.array([[0, -phi[2], phi[1]], [phi[2], 0, -phi[0]], [-phi[1], phi[0], 0]])
    if theta < 1e-6:
        return np.eye(3) - 0.5 * k
    return (
        np.eye(3)
        - (1 - np.cos(theta)) / theta**2 * k
        + (theta - np.sin(theta)) / theta**3 * (k @ k)
    )


def _drop_grazing(by_name, observations, opts) -> tuple[list[Observation], int]:
    """Observations whose plate is seen within ``max_incidence_deg`` of head-on."""
    limit = np.cos(np.radians(opts.max_incidence_deg))
    kept = []
    for o in observations:
        if isinstance(o, LidarObservation):
            centre, normal = o.centre, o.normal
        else:
            pose = o.board_pose(by_name[o.sensor].camera_matrix)
            if pose is None:
                kept.append(o)
                continue
            centre, normal = pose[:3, 3], pose[:3, 2]
        if abs(float(normal @ centre)) / max(np.linalg.norm(centre), 1e-9) >= limit:
            kept.append(o)
    return kept, len(observations) - len(kept)


def _slow_enough(
    tracks_all: list[Track], sample: Sample, offsets: dict[str, float], max_speed: float
) -> bool:
    # Sensors sharing a hardware clock (PTP) see the board at the same instant, so
    # motion costs them nothing; the speed limit protects estimated offsets only.
    ptp = {t.sensor.name: t.sensor.ptp for t in tracks_all}
    all_ptp = all(ptp.get(name, False) for name in sample.sensors)
    for name in sample.sensors:
        track = track_for(tracks_all, name, sample.board, sample.time, offsets[name])
        if track is None:
            return False
        speed = track.speed(sample.time + offsets[name])
        if not all_ptp and np.isfinite(speed) and speed > max_speed:
            return False
    return True


def prepare(
    sensors: list[Sensor],
    observations: list[Observation],
    opts: SolveOptions,
    warm_poses: dict[str, np.ndarray] | None = None,
):
    """Tracks, offsets, samples, initial poses and boards: everything before the solve."""
    by_name = {s.name: s for s in sensors}
    if len(by_name) != len(sensors):
        raise ValueError("sensor names must be unique")
    reference = opts.reference or min(by_name)
    if reference not in by_name:
        raise ValueError(f"reference sensor {reference!r} is not in the session")
    # Several per-target detectors may claim one LiDAR cluster: keep the claim whose
    # model fits best, decided per track, before anything is tracked.
    observations, incidence_dropped = _drop_grazing(by_name, observations, opts)
    observations, identity_report = identity.resolve(observations, sensors=by_name)
    identity_report.incidence_dropped = incidence_dropped
    tracks = build_tracks(
        by_name, observations, opts.max_gap, smooth_window=opts.smooth_window
    )
    if opts.initial_offsets is not None:
        offsets = {n: float(opts.initial_offsets.get(n, 0.0)) for n in by_name}
    elif opts.estimate_offsets:
        offsets = estimate_offsets(by_name, tracks, reference, opts.max_offset)
    else:
        offsets = {n: 0.0 for n in by_name}
    samples = build_samples(tracks, offsets, opts.sample_step)
    samples = [s for s in samples if _slow_enough(tracks, s, offsets, opts.max_speed)]
    if not samples:
        raise ValueError(
            "no time where two sensors see the same board; check topics, boards and clocks"
        )
    edges = estimate_edges(by_name, tracks, samples, offsets)
    poses = (
        dict(warm_poses)
        if warm_poses is not None
        else spanning_tree_poses(by_name, edges, reference, opts.reference_pose)
    )
    front = _front_normal_in_board(tracks)
    boards, kept = [], []
    for i, s in enumerate(samples):
        t = None
        for name in sorted(s.sensors, key=lambda n: by_name[n].kind != "camera"):
            track = track_for(tracks, name, s.board, s.time, offsets[name])
            t = _board_pose_from(
                by_name[name], poses[name], track.at(s.time + offsets[name]), front
            )
            if t is not None:
                break
        if t is not None:
            boards.append(t)
            kept.append(i)
    samples = [samples[i] for i in kept]
    keep = _thin(samples, boards, opts)
    return (
        by_name,
        reference,
        tracks,
        offsets,
        [samples[i] for i in keep],
        edges,
        poses,
        front,
        [boards[i] for i in keep],
        identity_report,
    )


def solve(
    sensors: list[Sensor],
    observations: list[Observation],
    opts: SolveOptions | None = None,
    fixed_poses: dict[str, np.ndarray] | None = None,
) -> Solution:
    """Calibrate every sensor from board observations (see :func:`_solve_relative`).

    Stamps are moved to a session-relative origin first and moved back in the result.
    Recorded stamps are epoch seconds (about 1.7e9), where float64 resolves only about
    0.24 us: the solver's finite-difference step on a clock offset (about 1e-8 s) then
    rounds away, every offset derivative is zero and only the prior constrains the
    offsets. Simulated stamps start at 0, which is why only recordings showed it (#153).
    """
    if not observations:
        return _solve_relative(sensors, observations, opts, fixed_poses)
    origin = float(min(o.stamp for o in observations))
    shifted = [dataclasses.replace(o, stamp=o.stamp - origin) for o in observations]
    solution = _solve_relative(sensors, shifted, opts, fixed_poses)
    for sample in solution.samples:
        sample.time += origin
    for block in solution.blocks:
        block.time += origin
    solution.stats["time_origin"] = origin
    return solution


def _solve_relative(
    sensors: list[Sensor],
    observations: list[Observation],
    opts: SolveOptions | None = None,
    fixed_poses: dict[str, np.ndarray] | None = None,
) -> Solution:
    """Calibrate every sensor from board observations.

    Clock offsets and poses are coupled: the joint solve refines offsets but can stall
    in a local minimum when they start far off. So the solve runs in passes: after each,
    offsets are re-estimated by aligning every sensor's board path with an anchor's in
    the reference frame (now that poses are known), and the next pass starts from there.
    """
    opts = SolveOptions() if opts is None else opts
    if fixed_poses is not None:
        # Scoring mode: sensor poses and offsets stay as given; only board poses move.
        return _solve_once(
            sensors, observations, opts, warm_poses=fixed_poses, fixed=True
        )
    solution = _solve_once(sensors, observations, opts)
    if not opts.estimate_offsets or opts.initial_offsets is not None:
        return solution
    for _ in range(max(opts.offset_passes - 1, 0)):
        by_name = {s.name: s for s in sensors}
        tracks = build_tracks(
            by_name, observations, opts.max_gap, smooth_window=opts.smooth_window
        )
        aligned = align_offsets(
            by_name,
            tracks,
            solution.poses,
            solution.offsets,
            solution.reference,
            opts.max_offset,
        )
        pass_opts = SolveOptions(**{**opts.__dict__, "initial_offsets": aligned})
        solution = _solve_once(
            sensors, observations, pass_opts, warm_poses=solution.poses
        )
        solution.stats["aligned_offsets"] = aligned
    return solution


def _solve_once(
    sensors: list[Sensor],
    observations: list[Observation],
    opts: SolveOptions,
    warm_poses: dict[str, np.ndarray] | None = None,
    fixed: bool = False,
) -> Solution:
    (
        by_name,
        reference,
        tracks,
        offsets,
        samples,
        edges,
        poses,
        front,
        boards,
        identity_report,
    ) = prepare(sensors, observations, opts, warm_poses)
    problem = _Problem(
        by_name,
        tracks,
        samples,
        poses,
        offsets,
        boards,
        front,
        opts,
        reference,
        fixed=fixed,
    )
    # Clock offsets sit in a long shallow valley (the per-sample board poses absorb most
    # of a timing error), so the default tolerances stop well short of the minimum.
    common = {
        "jac_sparsity": problem.sparsity(),
        "loss": opts.loss,
        "f_scale": opts.f_scale,
        "x_scale": "jac",
        "method": "trf",
        "max_nfev": opts.max_nfev,
        "ftol": 1e-12,
        "xtol": 1e-10,
        "gtol": 1e-10,
    }
    result = least_squares(problem.residuals, problem.x0, **common)
    # Measure each sensor's noise at the solution, then re-solve with it. Not when scoring fixed extrinsics: noise measured against a bad estimate would
    # absorb its error.
    if opts.lidar_noise == "estimated" and not fixed:
        for _ in range(opts.noise_passes):
            _estimate_noise(problem, result.x)
            result = least_squares(problem.residuals, result.x, **common)

    # Drop residual blocks far outside the noise model, then re-solve. Not when scoring
    # fixed extrinsics: dropping the worst held-out blocks would flatter a bad estimate.
    rejected = 0
    for g, rms in [] if fixed else problem.block_rms(result.x):
        bad = g.active & (rms > opts.outlier_sigma)
        g.active &= ~bad
        rejected += int(bad.sum())
    if rejected:
        result = least_squares(problem.residuals, result.x, **common)

    poses_x, offsets_x, boards_x = problem.poses(result.x)
    blocks = []
    for g, rms in problem.block_rms(result.x):
        for b, t, r, a in zip(g.samples, g.times, rms, g.active):
            if a and r > 0:
                blocks.append(
                    BlockResidual(
                        int(b), g.sensor, samples[b].board, float(t), float(r)
                    )
                )
    inflation = _correlation_inflation(problem, result.x)
    rot, trans, off = _covariance(problem, result.x, result.jac, result.cost, inflation)
    return Solution(
        reference=reference,
        poses=poses_x,
        offsets=offsets_x,
        sigma_rotation_deg=rot,
        sigma_translation_m=trans,
        sigma_offset_s=off,
        samples=samples,
        board_poses=boards_x,
        blocks=blocks,
        edges_initial={(e.a, e.b): e.t_a_b for e in edges},
        rejected_blocks=rejected,
        cost=float(result.cost),
        stats={
            "nfev": int(result.nfev),
            "status": int(result.status),
            "samples": len(samples),
            "residual_blocks": len(blocks),
            "initial_offsets": offsets,
            "dropped_detections": int(sum(getattr(t, "dropped", 0) for t in tracks)),
            "noise": {
                "lidar": {
                    name: dict(
                        zip(
                            (
                                "across_m",
                                "along_m",
                                "depth_m",
                                "tilt_across",
                                "tilt_along",
                            ),
                            (float(v) for v in sig),
                        ),
                        at_range_m=problem.lidar_range[name],
                    )
                    for name, sig in problem.lidar_sigmas.items()
                },
                "pixel": dict(problem.pixel_sigma),
                "inflation": inflation,
            },
            "incidence_dropped": identity_report.incidence_dropped,
            "identity": {
                "tracks": identity_report.tracks,
                "decided": identity_report.decided,
                "ambiguous": identity_report.ambiguous,
                "dropped_claims": identity_report.dropped_claims,
            },
        },
    )
