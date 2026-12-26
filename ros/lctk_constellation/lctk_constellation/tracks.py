"""Per-sensor, per-board tracks and the samples built from them.

A track holds one sensor's observations of one board in stamp order and answers
"what did this sensor measure at time t?" by linear interpolation between the two
neighbouring observations. Interpolation is refused across a gap longer than
``max_gap`` (the board may have left the view) and outside the observed span.

Samples are the unit the solver consumes: a board, a reference time on a shared grid,
and the sensors whose tracks cover that time. Clock offsets shift where each track
is read (``t + offset``), so samples are built once and re-read as offsets change.
"""

from __future__ import annotations

import itertools
from collections import defaultdict
from dataclasses import dataclass

import numpy as np

from .observations import CameraObservation, LidarObservation, Observation, Sensor


@dataclass(frozen=True)
class LidarMeasurement:
    centre: np.ndarray
    normal: np.ndarray


@dataclass(frozen=True)
class CameraMeasurement:
    pixels: np.ndarray
    board_points: np.ndarray


class Track:
    """One sensor's observations of one board."""

    def __init__(
        self,
        sensor: Sensor,
        board: str,
        observations: list[Observation],
        max_gap: float,
        smooth_window: float = 0.5,
    ):
        if not observations:
            raise ValueError("a track needs at least one observation")
        ordered = sorted(observations, key=lambda o: o.stamp)
        self.sensor = sensor
        self.board = board
        self.max_gap = max_gap
        self.smooth_window = smooth_window
        self.observations = ordered
        self.stamps = np.array([o.stamp for o in ordered])
        self._centres = None

    @property
    def kind(self) -> str:
        return self.sensor.kind

    def arrays(self) -> dict[str, np.ndarray]:
        """Stacked, smoothed measurements for vectorised interpolation.

        Raw detections are smoothed with a local quadratic fit over ``smooth_window``
        before anything reads them. Interpolating raw samples would give a reading
        halfway between two frames half the noise variance of a reading on a frame,
        and the solver would then bias clock offsets toward half-frame positions.
        """
        if not hasattr(self, "_arrays"):
            if self.kind == "lidar":
                raw = np.hstack(
                    [
                        np.array([o.centre for o in self.observations]),
                        np.array([o.normal for o in self.observations]),
                    ]
                )
                keep = _inliers(self.stamps, raw, self.smooth_window, self.max_gap)
                self._keep = keep
                self.dropped = int((~keep).sum())
                grid, smooth = _smooth(
                    self.stamps[keep], raw[keep], self.smooth_window, self.max_gap
                )
                normal = smooth[:, 3:] / np.linalg.norm(
                    smooth[:, 3:], axis=1, keepdims=True
                )
                self._arrays = {"grid": grid, "centre": smooth[:, :3], "normal": normal}
                kept = [o for o, k in zip(self.observations, keep) if k]
                if kept and all(
                    o.centre_cov is not None and o.normal_cov is not None for o in kept
                ):
                    self._arrays["centre_cov"] = _windowed_mean(
                        self.stamps[keep],
                        np.array([o.centre_cov for o in kept]),
                        grid,
                        self.smooth_window,
                    )
                    self._arrays["normal_cov"] = _windowed_mean(
                        self.stamps[keep],
                        np.array([o.normal_cov for o in kept]),
                        grid,
                        self.smooth_window,
                    )
            else:
                pixels = np.array([o.pixels for o in self.observations])
                raw = pixels.reshape(len(pixels), -1)
                keep = _inliers(self.stamps, raw, self.smooth_window, self.max_gap)
                self._keep = keep
                self.dropped = int((~keep).sum())
                grid, flat = _smooth(
                    self.stamps[keep], raw[keep], self.smooth_window, self.max_gap
                )
                self._arrays = {
                    "grid": grid,
                    "pixels": flat.reshape((len(grid),) + pixels.shape[1:]),
                    "board_points": self.observations[0].board_points,
                }
        return self._arrays

    def inlier_mask(self) -> np.ndarray:
        """Which observations the prefilter kept (see :func:`_inliers`)."""
        self.arrays()
        return self._keep

    def normals(self) -> np.ndarray:
        """Sensor-facing board normal per observation (camera: from PnP).

        Prefilter rejects are NaN, like a failed PnP: one bad detection would otherwise
        spike the speed and turn rate read from these, and the speed gate would then
        drop every sample near it.
        """
        if not hasattr(self, "_normals"):
            rows = []
            for obs in self.observations:
                if isinstance(obs, LidarObservation):
                    rows.append(obs.normal)
                else:
                    t = obs.board_pose(self.sensor.camera_matrix)
                    if t is None:
                        rows.append(np.full(3, np.nan))
                    else:
                        n = t[:3, 2]
                        rows.append(-n if np.dot(n, t[:3, 3]) > 0 else n)
            self._normals = np.asarray(rows, dtype=float)
            self._normals[~self.inlier_mask()] = np.nan
        return self._normals

    def angular_rate(self, t: float, window: float = 0.6) -> float:
        """Rate (rad/s) at which the board normal turns around ``t``; rotation-invariant."""
        if self._neighbours(t) is None:
            return float("nan")
        lo = int(np.searchsorted(self.stamps, t - window / 2))
        hi = int(np.searchsorted(self.stamps, t + window / 2, side="right"))
        if hi - lo < 3:
            return float("nan")
        times = self.stamps[lo:hi] - t
        n = self.normals()[lo:hi]
        ok = np.all(np.isfinite(n), axis=1)
        if ok.sum() < 3 or np.ptp(times[ok]) < window / 3:
            return float("nan")
        return float(np.linalg.norm(np.polyfit(times[ok], n[ok], 1)[0]))

    def motion_profile(
        self, step: float = 0.02, window: float = 0.6
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Board speed (m/s) and normal turn rate (rad/s) on a uniform grid, computed once.

        Centres and normals are resampled onto the grid, then differentiated over
        ``window`` (a central difference across it), which averages detection noise
        the way a line fit does at a fraction of the cost. Grid points the track does
        not cover are NaN.
        """
        key = (step, window)
        cache = getattr(self, "_profiles", {})
        if key in cache:
            return cache[key]
        start, end = self.span()
        times = np.arange(start, end + step / 2, step)
        half = max(int(np.rint(window / 2 / step)), 1)
        speed = np.full(len(times), np.nan)
        turn = np.full(len(times), np.nan)
        if len(times) > 2 * half and len(self.stamps) >= 3:
            valid = self.valid_at(times)
            # Interpolate across rejected or failed observations, not through them.
            cs, ns = self.centres(), self.normals()
            okc = np.all(np.isfinite(cs), axis=1)
            okn = np.all(np.isfinite(ns), axis=1)
            c = np.column_stack(
                [np.interp(times, self.stamps[okc], cs[okc, i]) for i in range(3)]
                if okc.sum() >= 2
                else [np.full(len(times), np.nan)] * 3
            )
            n = np.column_stack(
                [np.interp(times, self.stamps[okn], ns[okn, i]) for i in range(3)]
                if okn.sum() >= 2
                else [np.full(len(times), np.nan)] * 3
            )
            span = 2 * half * step
            speed[half:-half] = (
                np.linalg.norm(c[2 * half :] - c[: -2 * half], axis=1) / span
            )
            turn[half:-half] = (
                np.linalg.norm(n[2 * half :] - n[: -2 * half], axis=1) / span
            )
            ok = valid.copy()
            ok[half:-half] &= valid[2 * half :] & valid[: -2 * half]
            ok[:half] = False
            ok[-half:] = False
            speed[~ok] = np.nan
            turn[~ok] = np.nan
        cache[key] = (times, speed, turn)
        self._profiles = cache
        return cache[key]

    def valid_at(self, times: np.ndarray) -> np.ndarray:
        """Vectorised coverage test matching :meth:`at`."""
        stamps = self.stamps
        if len(stamps) == 1:
            return np.abs(times - stamps[0]) <= self.max_gap / 2
        hi = np.clip(np.searchsorted(stamps, times), 1, len(stamps) - 1)
        gap = stamps[hi] - stamps[hi - 1]
        inside = (times >= stamps[0]) & (times <= stamps[-1])
        return inside & (gap <= self.max_gap)

    def interp(self, key: str, times: np.ndarray) -> np.ndarray:
        """Linear interpolation of a stacked measurement at ``times`` (no coverage test)."""
        arr = self.arrays()
        values, grid = arr[key], arr["grid"]
        flat = values.reshape(len(values), -1)
        if len(grid) == 1:
            return np.repeat(flat, len(times), axis=0).reshape(
                (len(times),) + values.shape[1:]
            )
        out = np.empty((len(times), flat.shape[1]))
        for c in range(flat.shape[1]):
            out[:, c] = np.interp(times, grid, flat[:, c])
        return out.reshape((len(times),) + values.shape[1:])

    def span(self) -> tuple[float, float]:
        return float(self.stamps[0]), float(self.stamps[-1])

    def centres(self) -> np.ndarray:
        """Board centre per observation, in the sensor frame (camera: from PnP).

        Prefilter rejects are NaN (see :meth:`normals`)."""
        if self._centres is None:
            rows = []
            for obs in self.observations:
                if isinstance(obs, LidarObservation):
                    rows.append(obs.centre)
                else:
                    t = obs.board_pose(self.sensor.camera_matrix)
                    rows.append(np.full(3, np.nan) if t is None else t[:3, 3])
            self._centres = np.asarray(rows, dtype=float)
            self._centres[~self.inlier_mask()] = np.nan
        return self._centres

    def _neighbours(self, t: float) -> tuple[int, int, float] | None:
        stamps = self.stamps
        if t < stamps[0] or t > stamps[-1]:
            # Allow an exact hit on a single-observation track.
            if len(stamps) == 1 and abs(t - stamps[0]) <= self.max_gap / 2:
                return 0, 0, 0.0
            return None
        hi = int(np.searchsorted(stamps, t))
        if hi < len(stamps) and stamps[hi] == t:
            return hi, hi, 0.0
        lo = hi - 1
        gap = stamps[hi] - stamps[lo]
        if gap > self.max_gap:
            return None
        return lo, hi, float((t - stamps[lo]) / gap)

    def at(self, t: float) -> LidarMeasurement | CameraMeasurement | None:
        """Measurement at time ``t`` (sensor clock), or None when not covered."""
        found = self._neighbours(t)
        if found is None:
            return None
        q = np.array([t])
        if self.kind == "lidar":
            centre = self.interp("centre", q)[0]
            normal = self.interp("normal", q)[0]
            return LidarMeasurement(centre, normal / np.linalg.norm(normal))
        return CameraMeasurement(
            self.interp("pixels", q)[0], self.arrays()["board_points"]
        )

    def speed(self, t: float, window: float = 0.6) -> float:
        """Board speed (m/s) around time ``t``: a line fit to the centres within ``window``.

        Frame-to-frame differences are dominated by detection noise (2 cm at 10 Hz is
        already 0.2 m/s), so speed is the slope of a least-squares line through every
        centre in the window.
        """
        if self._neighbours(t) is None:
            return float("nan")
        lo = int(np.searchsorted(self.stamps, t - window / 2))
        hi = int(np.searchsorted(self.stamps, t + window / 2, side="right"))
        if hi - lo < 3:
            return float("nan")
        times = self.stamps[lo:hi] - t
        c = self.centres()[lo:hi]
        ok = np.all(np.isfinite(c), axis=1)
        if ok.sum() < 3 or np.ptp(times[ok]) < window / 3:
            return float("nan")
        slope = np.polyfit(times[ok], c[ok], 1)[0]
        return float(np.linalg.norm(slope))


def _windowed_mean(
    stamps: np.ndarray, values: np.ndarray, grid: np.ndarray, window: float
) -> np.ndarray:
    """Mean of the per-detection matrices within half a window of each grid time.

    A plain mean of covariances stays positive semi-definite, unlike a local
    polynomial fit. It describes the noise of one detection near that time, the
    same thing the scalar sigmas describe.
    """
    lo = np.searchsorted(stamps, grid - window / 2)
    hi = np.searchsorted(stamps, grid + window / 2, side="right")
    near = np.clip(np.searchsorted(stamps, grid), 0, len(stamps) - 1)
    out = np.empty((len(grid),) + values.shape[1:])
    for i, (a, b) in enumerate(zip(lo, hi)):
        out[i] = values[a:b].mean(axis=0) if b > a else values[near[i]]
    return out


def _smooth(
    stamps: np.ndarray,
    values: np.ndarray,
    window: float,
    max_gap: float,
    step: float = 0.02,
) -> tuple[np.ndarray, np.ndarray]:
    """Local quadratic fit over ``window``, evaluated on a uniform ``step`` grid.

    Evaluating on a fine grid (not at the detection stamps) keeps the variance of an
    interpolated reading the same wherever it falls. Segments separated by a gap longer
    than ``max_gap`` are smoothed independently; a track too short to fit is returned
    as is, on its own stamps.
    """
    values = values.astype(float)
    if window <= 0 or len(stamps) < 5:
        return stamps.astype(float).copy(), values.copy()

    breaks = np.concatenate(
        [[0], np.flatnonzero(np.diff(stamps) > max_gap) + 1, [len(stamps)]]
    )
    half = window / 2
    grids, outs = [], []
    for a, b in itertools.pairwise(breaks):
        t = stamps[a:b]
        v = values[a:b]
        if b - a < 5 or t[-1] - t[0] < step:
            grids.append(t.astype(float))
            outs.append(v.copy())
            continue
        g = np.arange(t[0], t[-1] + step / 2, step)
        g[-1] = min(g[-1], t[-1])
        lo = np.searchsorted(t, g - half)
        hi = np.searchsorted(t, g + half, side="right")
        out = np.empty((len(g), v.shape[1]))
        for i in range(len(g)):
            sel = slice(lo[i], hi[i])
            n = hi[i] - lo[i]
            dt = t[sel] - g[i]
            if n >= 5 and np.ptp(dt) > 0:
                design = np.column_stack([np.ones(n), dt, dt * dt])
                coef, *_ = np.linalg.lstsq(design, v[sel], rcond=None)
                out[i] = coef[0]
            else:
                out[i] = np.array(
                    [np.interp(g[i], t, v[:, c]) for c in range(v.shape[1])]
                )
        grids.append(g)
        outs.append(out)
    return np.concatenate(grids), np.vstack(outs)


def _inliers(
    stamps: np.ndarray,
    values: np.ndarray,
    window: float,
    max_gap: float,
    k: float = 4.0,
) -> np.ndarray:
    """Detections consistent with a local median: drop jumps before smoothing spreads them.

    Each detection is compared with the component-wise median of its window; a
    deviation beyond ``k`` times the track's median absolute deviation (with a floor)
    marks it an outlier. A least-squares smoother would otherwise smear one bad
    detection over every neighbour within the window.
    """
    half = window / 2
    lo = np.searchsorted(stamps, stamps - half)
    hi = np.searchsorted(stamps, stamps + half, side="right")
    dev = np.zeros(len(stamps))
    for i in range(len(stamps)):
        if hi[i] - lo[i] >= 3:
            dev[i] = np.linalg.norm(
                values[i] - np.median(values[lo[i] : hi[i]], axis=0)
            )
    mad = np.median(dev)
    return (
        dev <= k * max(mad, 1e-9) + 1e-9
        if mad > 0
        else np.ones(len(stamps), dtype=bool)
    )


@dataclass
class Sample:
    """A board at one reference time, with the sensors that cover it."""

    board: str
    time: float
    sensors: tuple[str, ...]


def build_tracks(
    sensors: dict[str, Sensor],
    observations: list[Observation],
    max_gap: float,
    segment_gap: float | None = None,
    smooth_window: float = 0.5,
) -> list[Track]:
    """Group observations by (sensor, board); split a track wherever the stream breaks.

    ``segment_gap`` (default ``4 * max_gap``) separates recordings: observations more
    than that apart start a new track, so separate bags of one rig become separate
    tracks rather than one track interpolated across the break.
    """
    segment_gap = 4 * max_gap if segment_gap is None else segment_gap
    groups: dict[tuple[str, str, tuple], list[Observation]] = defaultdict(list)
    for obs in observations:
        if obs.sensor not in sensors:
            raise ValueError(f"observation from unknown sensor {obs.sensor!r}")
        # A camera track keeps one marker set, so its corners can be interpolated.
        signature = (
            (obs.marker_ids, len(obs.pixels))
            if isinstance(obs, CameraObservation)
            else ()
        )
        groups[(obs.sensor, obs.board, signature)].append(obs)
    tracks = []
    for (name, board, _), obs in sorted(
        groups.items(), key=lambda kv: (kv[0][0], kv[0][1], str(kv[0][2]))
    ):
        obs = sorted(obs, key=lambda o: o.stamp)
        start = 0
        for i in range(1, len(obs) + 1):
            if i == len(obs) or obs[i].stamp - obs[i - 1].stamp > segment_gap:
                tracks.append(
                    Track(sensors[name], board, obs[start:i], max_gap, smooth_window)
                )
                start = i
    return tracks


def build_samples(
    tracks: list[Track], offsets: dict[str, float], step: float, min_sensors: int = 2
) -> list[Sample]:
    """Samples on a ``step`` grid wherever at least ``min_sensors`` tracks of a board overlap.

    Times are in the reference clock; a sensor with offset ``d`` is read at ``t + d``.
    A grid point is kept only if every listed sensor's track covers it.
    """
    by_board: dict[str, list[Track]] = defaultdict(list)
    for track in tracks:
        by_board[track.board].append(track)
    samples = []
    for board, board_tracks in sorted(by_board.items()):
        spans = [
            (
                tr.span()[0] - offsets.get(tr.sensor.name, 0.0),
                tr.span()[1] - offsets.get(tr.sensor.name, 0.0),
            )
            for tr in board_tracks
        ]
        start = min(s for s, _ in spans)
        end = max(e for _, e in spans)
        # Sample times follow a golden-ratio phase within each step so they never line up
        # with any sensor's frame grid: a sensor read exactly on its frames would see a
        # different noise level from one read between frames, which biases clock offsets.
        k = np.arange(int(np.ceil((end - start) / step)) + 1)
        times = start + (k + np.mod(k * 0.6180339887, 1.0)) * step
        for t in times:
            covering = []
            for track in board_tracks:
                if track.at(t + offsets.get(track.sensor.name, 0.0)) is not None:
                    covering.append(track.sensor.name)
            names = tuple(sorted(set(covering)))
            if len(names) >= min_sensors:
                samples.append(Sample(board, float(t), names))
    return samples


def track_for(
    tracks: list[Track], sensor: str, board: str, t: float, offset: float
) -> Track | None:
    """The track of ``sensor`` on ``board`` that covers reference time ``t``."""
    for track in tracks:
        if (
            track.sensor.name == sensor
            and track.board == board
            and track.at(t + offset) is not None
        ):
            return track
    return None
