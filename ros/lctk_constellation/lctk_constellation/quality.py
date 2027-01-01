"""Graph-level quality of a joint solution (Constellation #150).

- Per edge: how many samples two sensors share, the residual of each side, and the
  spread of the shared board positions and normals. A collinear walk or a flat walk
  without pan/tilt leaves directions of the edge unconstrained; such edges are flagged
  with what is missing.
- Loop consistency: the pairwise (initial) edge estimates composed around every cycle
  of the sensor graph. The joint solution is consistent by construction; the pairwise
  loops are not, and a large closure error names a sensor whose data disagree.
- Held-out evaluation (ADR-0009 style): solve on all but one fold of samples, score
  the residuals of the held-out fold with the fixed extrinsics.
"""

from __future__ import annotations

import math
from collections import defaultdict
from dataclasses import dataclass, field

import numpy as np

from . import geometry
from .solve import Solution


@dataclass
class EdgeQuality:
    a: str
    b: str
    samples: int
    rms_a: float
    rms_b: float
    position_spread_m: tuple[float, float, float]  # sqrt eigenvalues, ascending
    normal_spread_deg: tuple[
        float, float
    ]  # two largest sqrt eigenvalues of the normals, degrees
    degenerate: list[str] = field(default_factory=list)


@dataclass
class LoopQuality:
    cycle: tuple[str, ...]
    rotation_deg: float
    translation_m: float


@dataclass
class Stability:
    """Each sensor's pose solved from the first and second half of the session."""

    rotation_deg: dict[str, float]
    translation_m: dict[str, float]
    moved: list[str]
    note: str = ""
    # The difference each sensor had to exceed to count as moved: the fixed limit, or
    # three sigma of the two halves' combined uncertainty when that is larger (#170).
    limit_rotation_deg: dict[str, float] = field(default_factory=dict)
    limit_translation_m: dict[str, float] = field(default_factory=dict)


@dataclass
class Report:
    edges: list[EdgeQuality]
    loops: list[LoopQuality]
    sensor_rms: dict[str, float]
    worst_sensor: str | None
    held_out_rms: dict[str, float] = field(default_factory=dict)
    stability: Stability | None = None
    # Per sensor, the share of frames missing while it tracked the board (#170).
    frame_loss: dict[str, float] = field(default_factory=dict)

    def as_dict(self) -> dict:
        return {
            "edges": [e.__dict__ for e in self.edges],
            "loops": [
                {
                    "cycle": list(c.cycle),
                    "rotation_deg": c.rotation_deg,
                    "translation_m": c.translation_m,
                }
                for c in self.loops
            ],
            "sensor_rms": self.sensor_rms,
            "worst_sensor": self.worst_sensor,
            "held_out_rms": self.held_out_rms,
            "stability": None if self.stability is None else self.stability.__dict__,
            "frame_loss": self.frame_loss,
        }


def _spread(solution: Solution, indices: list[int]) -> tuple[tuple, tuple]:
    if len(indices) < 3:
        return (0.0, 0.0, 0.0), (0.0, 0.0)
    pos = np.array([solution.board_poses[i][:3, 3] for i in indices])
    normals = np.array([solution.board_poses[i][:3, 2] for i in indices])
    ev = np.sqrt(np.clip(np.linalg.eigvalsh(np.cov(pos.T)), 0, None))
    en = np.sqrt(np.clip(np.linalg.eigvalsh(np.cov(normals.T)), 0, None))
    return tuple(float(x) for x in ev), (
        float(np.degrees(en[1])),
        float(np.degrees(en[2])),
    )


def edge_quality(
    solution: Solution,
    min_line_spread: float = 0.15,
    min_plane_spread: float = 0.05,
    min_normal_spread_deg: float = 5.0,
) -> list[EdgeQuality]:
    shared: dict[tuple[str, str], list[int]] = defaultdict(list)
    for i, s in enumerate(solution.samples):
        names = sorted(s.sensors)
        for x in range(len(names)):
            for y in range(x + 1, len(names)):
                shared[(names[x], names[y])].append(i)
    rms: dict[tuple[int, str], float] = {
        (b.sample, b.sensor): b.rms for b in solution.blocks
    }
    out = []
    for (a, b), idx in sorted(shared.items()):
        pos, nor = _spread(solution, idx)
        flags = []
        if pos[1] < min_line_spread:
            flags.append("collinear board positions: walk a curve, not a line")
        elif pos[0] < min_plane_spread and nor[1] < min_normal_spread_deg:
            flags.append(
                "flat walk without tilt: vary the height or pan and tilt the board"
            )
        if nor[1] < min_normal_spread_deg / 2:
            flags.append("board normal barely changes: pan and tilt the board")
        ra = [rms[(i, a)] for i in idx if (i, a) in rms]
        rb = [rms[(i, b)] for i in idx if (i, b) in rms]
        out.append(
            EdgeQuality(
                a,
                b,
                len(idx),
                float(np.sqrt(np.mean(np.square(ra)))) if ra else float("nan"),
                float(np.sqrt(np.mean(np.square(rb)))) if rb else float("nan"),
                pos,
                nor,
                flags,
            )
        )
    return out


def loop_consistency(
    solution: Solution, skip: set[tuple[str, str]] = frozenset()
) -> list[LoopQuality]:
    """Closure error of the pairwise initial estimates around every cycle of the graph:
    each triangle, plus the longer cycle each remaining non-tree edge closes.

    Edges in ``skip`` (degenerate ones) are left out: their pairwise estimate is
    unconstrained by construction and would dominate every loop through them.
    """
    edges = {
        k: v
        for k, v in solution.edges_initial.items()
        if k not in skip and k[::-1] not in skip
    }
    for (a, b), t in list(edges.items()):
        edges[(b, a)] = geometry.invert(t)
    names = sorted({n for pair in edges for n in pair})
    loops = []
    for i, a in enumerate(names):
        for j in range(i + 1, len(names)):
            b = names[j]
            for c in names[j + 1 :]:
                if (a, b) in edges and (b, c) in edges and (c, a) in edges:
                    closure = edges[(a, b)] @ edges[(b, c)] @ edges[(c, a)]
                    loops.append(
                        LoopQuality(
                            (a, b, c),
                            geometry.rotation_angle_deg(np.eye(4), closure),
                            float(np.linalg.norm(closure[:3, 3])),
                        )
                    )
    return loops + _fundamental_cycles(edges)


def _fundamental_cycles(edges: dict) -> list[LoopQuality]:
    """Closure around the cycle each non-tree edge closes, for cycles longer than three.

    Triangles are reported by ``loop_consistency`` directly; together they cover the
    graph's cycle space, so a sensor whose pairwise estimates disagree shows up in a
    loop however it is connected.
    """
    names = sorted({n for pair in edges for n in pair})
    if not names:
        return []
    root = names[0]
    parent = {root: None}
    pose = {root: np.eye(4)}
    order = [root]
    for node in order:
        for (a, b), t in sorted(edges.items()):
            if a == node and b not in parent:
                parent[b] = a
                pose[b] = pose[a] @ t
                order.append(b)

    def path(n):
        out = []
        while n is not None:
            out.append(n)
            n = parent[n]
        return out

    loops = []
    seen = set()
    for (a, b), t in sorted(edges.items()):
        if a not in pose or b not in pose or parent.get(b) == a or parent.get(a) == b:
            continue
        key = frozenset((a, b))
        if key in seen:
            continue
        seen.add(key)
        pa, pb = path(a), path(b)
        common = next(n for n in pa if n in pb)
        cycle = tuple(
            pa[: pa.index(common) + 1] + list(reversed(pb[: pb.index(common)]))
        )
        if len(cycle) <= 3:
            continue
        closure = geometry.invert(pose[a] @ t) @ pose[b]
        loops.append(
            LoopQuality(
                cycle,
                geometry.rotation_angle_deg(np.eye(4), closure),
                float(np.linalg.norm(closure[:3, 3])),
            )
        )
    return loops


STABILITY_SIGMAS = 3.0


def stability(
    sensors, observations, opts, rotation_deg: float = 0.5, translation_m: float = 0.03
) -> Stability:
    """Solve each half of the session and compare every sensor's pose between them.

    A sensor bumped mid-session, or loose in its mount, moves between the halves while
    the others stay put; it is named. If every sensor but the reference moved, the
    reference is the likelier one, and the note says so.
    """
    from .solve import solve  # local: avoid a cycle at import time

    stamps = np.array([o.stamp for o in observations])
    middle = float(np.median(stamps))
    try:
        first = solve(sensors, [o for o in observations if o.stamp <= middle], opts)
        second = solve(sensors, [o for o in observations if o.stamp > middle], opts)
    except ValueError as exc:
        # Each half must connect the whole graph on its own; a session that covered
        # some pairs only early or only late cannot be checked this way.
        return Stability(
            {}, {}, [], f"not checked: a half could not be solved on its own ({exc})"
        )
    rot, trans, moved = {}, {}, []
    limit_rot, limit_trans = {}, {}
    for name in sorted(set(first.poses) & set(second.poses)):
        if name == first.reference:
            continue
        a, b = first.poses[name], second.poses[name]
        rot[name] = geometry.rotation_angle_deg(a, b)
        trans[name] = float(np.linalg.norm(a[:3, 3] - b[:3, 3]))
        # Two halves of a thin session (frames lost on a loaded host, say) disagree
        # more without anything having moved; a move must also exceed their noise.
        limit_rot[name] = max(
            rotation_deg,
            STABILITY_SIGMAS
            * math.hypot(
                first.sigma_rotation_deg.get(name, 0.0),
                second.sigma_rotation_deg.get(name, 0.0),
            ),
        )
        limit_trans[name] = max(
            translation_m,
            STABILITY_SIGMAS
            * math.hypot(
                first.sigma_translation_m.get(name, 0.0),
                second.sigma_translation_m.get(name, 0.0),
            ),
        )
        if rot[name] > limit_rot[name] or trans[name] > limit_trans[name]:
            moved.append(name)
    note = ""
    if moved and len(moved) == len(rot) and len(rot) > 1:
        note = (
            f"every sensor moved relative to the reference {first.reference!r}: the "
            "reference itself is the likelier one to have moved"
        )
        moved = [first.reference]
    return Stability(rot, trans, moved, note, limit_rot, limit_trans)


def frame_loss(observations, gap_s: float = 1.0) -> dict[str, float]:
    """Per sensor, the share of frames missing while it was tracking the board.

    A sensor observing the board produces one observation per frame. Within a
    stretch of observations no more than ``gap_s`` apart (the board in view), the
    sensor's own period -- a low percentile of its intervals -- says how many frames
    there should have been; the rest were skipped, typically by a detector that fell
    behind on a loaded host. Stretches where the board left the view do not count.
    """
    by_sensor: dict[str, list[float]] = {}
    for o in observations:
        by_sensor.setdefault(o.sensor, []).append(float(o.stamp))
    out = {}
    for name, stamps in by_sensor.items():
        t = np.unique(np.asarray(stamps))
        if len(t) < 10:
            continue
        gaps = np.diff(t)
        tracked = gaps[gaps <= gap_s]
        if len(tracked) < 5:
            continue
        period = float(np.percentile(tracked, 10))
        if period <= 0:
            continue
        expected = float(np.sum(np.maximum(1.0, np.round(tracked / period))))
        out[name] = max(0.0, 1.0 - len(tracked) / expected)
    return out


def score(solution: dict, truth: dict) -> dict[str, dict[str, float]]:
    """Per-sensor error of a ``solution.json`` against a ``truth.json`` (rendered scenes).

    Truth holds every sensor's pose in one world frame; it is re-expressed in the
    solution's reference first. Clock offsets compare relative to the reference.
    """
    reference = solution["reference"]
    world = {n: np.asarray(p, dtype=float) for n, p in truth["poses"].items()}
    to_ref = geometry.invert(world[reference])
    out = {}
    for name, pose in solution["poses"].items():
        if name == reference:
            continue
        expected = to_ref @ world[name]
        got = np.asarray(pose, dtype=float)
        offset_true = truth["offsets"][name] - truth["offsets"][reference]
        out[name] = {
            "rotation_deg": geometry.rotation_angle_deg(got, expected),
            "translation_m": float(np.linalg.norm(got[:3, 3] - expected[:3, 3])),
            "offset_error_s": float(solution["offsets_s"][name] - offset_true),
            "sigma_rotation_deg": float(solution["sigma_rotation_deg"].get(name, 0.0)),
            "sigma_translation_m": float(
                solution["sigma_translation_m"].get(name, 0.0)
            ),
            "sigma_offset_s": float(solution.get("sigma_offset_s", {}).get(name, 0.0)),
        }
    return out


def sensor_rms(solution: Solution) -> dict[str, float]:
    per: dict[str, list[float]] = defaultdict(list)
    for b in solution.blocks:
        per[b.sensor].append(b.rms)
    return {n: float(np.sqrt(np.mean(np.square(v)))) for n, v in per.items()}


def report(solution: Solution) -> Report:
    rms = sensor_rms(solution)
    worst = max(rms, key=rms.get) if rms else None
    edges = edge_quality(solution)
    skip = {(e.a, e.b) for e in edges if e.degenerate}
    return Report(edges, loop_consistency(solution, skip), rms, worst)


def held_out(sensors, observations, opts, folds: int = 4) -> dict[str, float]:
    """Mean held-out residual RMS per sensor over ``folds`` time-contiguous folds."""
    from .solve import SolveOptions, solve  # local: avoid a cycle at import time

    stamps = np.array([o.stamp for o in observations])
    edges = np.quantile(stamps, np.linspace(0, 1, folds + 1))
    per: dict[str, list[float]] = defaultdict(list)
    for k in range(folds):
        test = (stamps >= edges[k]) & (stamps <= edges[k + 1])
        train = [o for o, t in zip(observations, test) if not t]
        held = [o for o, t in zip(observations, test) if t]
        # A fold whose training part or held-out part cannot be solved on its own (one
        # sensor pair only seen in that fold, say) contributes nothing; it does not end
        # the evaluation of the others.
        try:
            trial = solve(sensors, train, opts)
            frozen = SolveOptions(
                **{
                    **opts.__dict__,
                    "initial_offsets": trial.offsets,
                    "estimate_offsets": False,
                }
            )
            scored = solve(sensors, held, frozen, fixed_poses=trial.poses)
        except ValueError:
            continue
        for b in scored.blocks:
            per[b.sensor].append(b.rms)
    return {n: float(np.sqrt(np.mean(np.square(v)))) for n, v in per.items()}
