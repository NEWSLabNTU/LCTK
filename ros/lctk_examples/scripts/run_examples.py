#!/usr/bin/env python3
"""Acceptance test: run the example projects end to end and check what they produce.

- simulation: render a rig with ground truth, `lctk run` it, and require every sensor
  within ROTATION_DEG / TRANSLATION_M of the truth and every clock offset within
  three sigma.
- examples with recordings: run each whose data is on this host (LCTK_DATA_ROOT, or
  the data root of a project directory given with --project NAME=DIR) and require a
  final result with a verdict. Examples whose data is absent are reported and skipped.

Slow (minutes per example) and machine-sensitive (#170), so it is its own recipe,
`just test-examples`, not part of `just test`.
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

ROTATION_DEG = 0.5
TRANSLATION_M = 0.05


def lctk(project: Path, *args: str) -> int:
    return subprocess.call(["lctk", "--project", str(project), *args])


def simulation(work: Path) -> list[str]:
    from ament_index_python.packages import get_package_share_directory
    from lctk_constellation import quality

    sim = work / "simulation"
    if not (sim / "bag" / "metadata.yaml").is_file():
        target = (
            Path(get_package_share_directory("lctk_launch"))
            / "config/targets/solid_600_aruco_1_v1.json5"
        )
        code = subprocess.call(
            [
                "ros2",
                "run",
                "lctk_constellation",
                "constellation",
                "render",
                "--out",
                str(sim),
                "--target",
                str(target),
            ]
        )
        if code:
            return [f"simulation: render failed ({code})"]
    if lctk(sim, "run", "--force"):
        return ["simulation: lctk run failed"]
    solution = json.loads((sim / "runs/latest/solution.json").read_text())
    truth = json.loads((sim / "truth.json").read_text())
    failures = []
    for name, e in quality.score(solution, truth).items():
        line = (
            f"{name}: {e['rotation_deg']:.3f} deg, {e['translation_m'] * 1000:.1f} mm, "
            f"offset error {e['offset_error_s'] * 1000:+.1f} ms "
            f"(sigma {e['sigma_offset_s'] * 1000:.1f})"
        )
        print(f"  {line}")
        offset_ok = (
            e["sigma_offset_s"] == 0.0
            or abs(e["offset_error_s"]) <= 3 * e["sigma_offset_s"]
        )
        if (
            e["rotation_deg"] > ROTATION_DEG
            or e["translation_m"] > TRANSLATION_M
            or not offset_ok
        ):
            failures.append(f"simulation: {line}")
    return failures


def recorded(name: str, source: Path, work: Path) -> list[str]:
    import shutil

    project = work / name
    if not project.exists():
        shutil.copytree(source, project)
    if lctk(project, "plan"):
        print(f"  {name}: skipped (plan reports gaps; is its data on this host?)")
        return []
    if lctk(project, "run", "--force"):
        return [f"{name}: lctk run failed"]
    solution = json.loads((project / "runs/latest/solution.json").read_text())
    if not (solution.get("run") or {}).get("final") or not solution.get("verdict"):
        return [f"{name}: no final result with a verdict"]
    print(f"  {name}: {solution['verdict']['level']}")
    return []


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--work", type=Path, default=Path("tmp/examples"))
    parser.add_argument("--examples", type=Path, required=True)
    parser.add_argument("only", nargs="*", help="example names (default: all)")
    args = parser.parse_args()
    args.work.mkdir(parents=True, exist_ok=True)
    names = args.only or sorted(p.name for p in args.examples.iterdir() if p.is_dir())
    failures = []
    for name in names:
        print(f"example {name}")
        if name == "simulation":
            failures += simulation(args.work)
        elif (args.examples / name / "lctk.yaml").is_file():
            text = (args.examples / name / "lctk.yaml").read_text()
            if "live:" in text and "bag:" not in text:
                print(f"  {name}: skipped (a live rig)")
                continue
            if not os.environ.get("LCTK_DATA_ROOT"):
                print(f"  {name}: skipped (set LCTK_DATA_ROOT to its recordings)")
                continue
            failures += recorded(name, args.examples / name, args.work)
    for failure in failures:
        print(f"FAIL {failure}", file=sys.stderr)
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
