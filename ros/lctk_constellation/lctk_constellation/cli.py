"""Command line: simulate scenes and solve recorded observations offline.

    constellation simulate --out obs.jsonl [--seed N] [--outliers F] [--collinear]
    constellation render --out DIR --target TARGET.json5 [--seed N] [--offsets JSON]
    constellation solve obs.jsonl [more.jsonl ...] --out DIR [--reference NAME]
                         [--ptp NAME ...] [--held-out FOLDS]

Several observation files (one per recording of the same rig) are merged before
solving, so short static recordings of different sensor pairs build one graph.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from . import export, observations, quality, sim
from .solve import SolveOptions, solve


def _simulate(args) -> int:
    offsets = json.loads(args.offsets) if args.offsets else {}
    scene = sim.default_scene(
        seed=args.seed,
        offsets=offsets,
        outlier_fraction=args.outliers,
        collinear=args.collinear,
    )
    sensors, obs, truth = sim.simulate(scene)
    observations.save(args.out, sensors, obs)
    if args.truth:
        Path(args.truth).write_text(
            json.dumps(
                {
                    "poses": {n: p.tolist() for n, p in truth.poses.items()},
                    "offsets": truth.offsets,
                },
                indent=2,
            )
        )
    print(f"wrote {len(obs)} observations from {len(sensors)} sensors to {args.out}")
    return 0


def _render(args) -> int:
    from . import sensor_sim

    offsets = json.loads(args.offsets) if args.offsets else {}
    scene = sim.default_scene(
        seed=args.seed, offsets=offsets, top_ring_spacing_deg=args.top_ring_spacing_deg
    )
    sensor_sim.render(scene, args.target, args.out)
    print(f"wrote {args.out}/bag, truth.json and session.yaml")
    print(f"run: just run {Path(args.out).resolve()}")
    return 0


def _score(args) -> int:
    solution = json.loads(Path(args.solution).read_text())
    truth = json.loads(Path(args.truth).read_text())
    worst_ok = True
    for name, e in quality.score(solution, truth).items():
        within = (
            e["rotation_deg"] <= 3 * max(e["sigma_rotation_deg"], 1e-6)
            and e["translation_m"] <= 3 * max(e["sigma_translation_m"], 1e-6)
            and (
                e["sigma_offset_s"] == 0.0
                or abs(e["offset_error_s"]) <= 3 * e["sigma_offset_s"]
            )
        )
        worst_ok &= within
        print(
            f"  {name:20s} {e['rotation_deg']:.3f} deg  {e['translation_m'] * 1000:.1f} mm  "
            f"offset error {e['offset_error_s'] * 1000:+.1f} ms "
            f"(sigma {e['sigma_offset_s'] * 1000:.1f})  "
            f"({'within' if within else 'OUTSIDE'} 3 sigma)"
        )
    return 0 if worst_ok else 1


def _solve(args) -> int:
    sensors_by_name = {}
    obs = []
    for path in args.inputs:
        sensors, items = observations.load(path)
        for s in sensors:
            known = sensors_by_name.get(s.name)
            if known is not None and known.kind != s.kind:
                raise SystemExit(
                    f"{path}: sensor {s.name!r} is a {s.kind} here and a {known.kind} elsewhere"
                )
            sensors_by_name.setdefault(s.name, s)
        obs.extend(items)
    sensors = list(sensors_by_name.values())
    if args.ptp:
        sensors = [
            observations.Sensor(
                s.name,
                s.kind,
                s.frame_id,
                s.name in args.ptp or s.ptp,
                s.camera_matrix,
                s.image_size,
            )
            for s in sensors
        ]
    opts = SolveOptions(
        reference=args.reference, max_gap=args.max_gap, max_speed=args.max_speed
    )
    solution = solve(sensors, obs, opts)
    rep = quality.report(solution)
    rep.frame_loss = quality.frame_loss(obs)
    if args.held_out:
        rep.held_out_rms = quality.held_out(sensors, obs, opts, args.held_out)
    if args.stability:
        rep.stability = quality.stability(sensors, obs, opts)
    inputs = ", ".join(str(Path(i).resolve()) for i in args.inputs)
    run = export.run_record(
        export.run_provenance({"solver_input": f"offline re-solve of {inputs}"}),
        final=True,
        observations=len(obs),
        rejected_spans=[],
        sensors_without_data=[],
        options=opts,
    )
    paths = export.write_all(
        args.out, solution, sensors, rep, args.parent_frame, run=run
    )
    print(f"verdict: {export.verdict(solution, rep, sensors, run).level}")
    print(
        f"reference: {solution.reference}  samples: {len(solution.samples)}  "
        f"rejected blocks: {solution.rejected_blocks}"
    )
    for name in sorted(solution.poses):
        t = solution.poses[name][:3, 3]
        print(
            f"  {name:20s} t=[{t[0]:+.4f} {t[1]:+.4f} {t[2]:+.4f}]  offset={solution.offsets[name] * 1000:+.1f} ms  "
            f"sigma={solution.sigma_rotation_deg.get(name, 0.0):.3f} deg/"
            f"{solution.sigma_translation_m.get(name, 0.0) * 1000:.1f} mm  rms={rep.sensor_rms.get(name, 0.0):.2f}"
        )
    for e in rep.edges:
        if e.degenerate:
            print(f"  edge {e.a}-{e.b}: " + "; ".join(e.degenerate))
    for loop in rep.loops:
        print(
            f"  loop {'-'.join(loop.cycle)}: {loop.rotation_deg:.3f} deg, {loop.translation_m * 1000:.1f} mm"
        )
    print("wrote " + ", ".join(str(p) for p in paths.values()))
    return 0


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        prog="constellation", description=__doc__.split("\n\n")[0]
    )
    sub = parser.add_subparsers(dest="command", required=True)
    p = sub.add_parser("simulate", help="write a simulated observation file")
    p.add_argument("--out", required=True)
    p.add_argument("--truth")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--offsets", help='JSON clock offsets, e.g. {"left_camera": -0.1}')
    p.add_argument("--outliers", type=float, default=0.0)
    p.add_argument("--collinear", action="store_true")
    p.set_defaults(func=_simulate)
    p = sub.add_parser(
        "render", help="render a scene into a rosbag2 recording with ground truth"
    )
    p.add_argument("--out", required=True)
    p.add_argument("--target", required=True, help="a solid Target Definition (json5)")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--offsets", help='JSON clock offsets, e.g. {"left_camera": -0.04}')
    p.add_argument("--top-ring-spacing-deg", type=float, default=1.33)
    p.set_defaults(func=_render)
    p = sub.add_parser("score", help="score a solution.json against a truth.json")
    p.add_argument("solution")
    p.add_argument("truth")
    p.set_defaults(func=_score)
    p = sub.add_parser("solve", help="solve one or more observation files")
    p.add_argument("inputs", nargs="+")
    p.add_argument("--out", required=True)
    p.add_argument("--reference")
    p.add_argument("--parent-frame")
    p.add_argument("--ptp", nargs="*", default=[])
    p.add_argument("--max-gap", type=float, default=0.3)
    p.add_argument("--max-speed", type=float, default=0.6)
    p.add_argument("--held-out", type=int, default=0, metavar="FOLDS")
    p.add_argument(
        "--stability",
        action="store_true",
        help="solve each half of the session and name any sensor that moved",
    )
    p.set_defaults(func=_solve)
    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
