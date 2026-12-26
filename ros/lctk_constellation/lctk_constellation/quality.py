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
class Report:
    edges: list[EdgeQuality]
    loops: list[LoopQuality]
    sensor_rms: dict[str, float]
    worst_sensor: str | None
    held_out_rms: dict[str, float] = field(default_factory=dict)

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
    """Closure error of the pairwise initial estimates around each triangle of the graph.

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
    return loops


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
