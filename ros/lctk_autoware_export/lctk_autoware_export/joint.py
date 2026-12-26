"""Export a Constellation joint solution into Autoware ``sensor_kit_calibration.yaml``.

The joint solution gives every sensor's pose in one reference frame. One sensor that
already has an entry in the kit YAML anchors the chain; every other mapped sensor is
written relative to the kit frame in one pass:

    T(kit -> child) = T(kit -> anchor) @ inv(T(ref -> anchor)) @ T(ref -> sensor) [@ link]

Camera poses in the solution are optical frames; Autoware entries name the
``camera_link`` frame, so the optical-to-link rotation is applied here, next to the
single-pair exporter's frame algebra.
"""

from __future__ import annotations

import argparse
import json
import shutil
import sys
from pathlib import Path

import numpy as np
from ruamel.yaml import YAML

from .export import DEFAULT_KIT_FRAME, ExportError
from .frames import (
    OPTICAL_IN_CAMERA_LINK,
    entry_to_transform,
    inv_transform,
    transform_to_entry,
)


def kit_entries(
    poses: dict[str, np.ndarray],
    kinds: dict[str, str],
    anchor: str,
    t_kit_anchor: np.ndarray,
    children: dict[str, str],
) -> dict[str, dict]:
    """Autoware entries for every sensor in ``children`` (sensor name -> child key)."""
    if anchor not in poses:
        raise ExportError(
            f"anchor sensor {anchor!r} is not in the solution ({sorted(poses)})"
        )
    anchor_pose = poses[anchor]
    if kinds.get(anchor) == "camera":
        # The kit entry of a camera names its camera_link; the solution holds the optical
        # frame. T(kit -> optical) = T(kit -> link) @ T(link -> optical).
        t_kit_anchor = t_kit_anchor @ OPTICAL_IN_CAMERA_LINK
    t_kit_ref = t_kit_anchor @ inv_transform(anchor_pose)
    out = {}
    for sensor, child in children.items():
        if sensor not in poses:
            raise ExportError(
                f"sensor {sensor!r} is not in the solution ({sorted(poses)})"
            )
        t = t_kit_ref @ poses[sensor]
        if kinds.get(sensor) == "camera":
            t = t @ inv_transform(OPTICAL_IN_CAMERA_LINK)
        out[child] = transform_to_entry(t)
    return out


def patch_joint(
    target,
    solution: dict,
    anchor: str,
    anchor_child: str,
    children: dict[str, str],
    kit_frame: str = DEFAULT_KIT_FRAME,
    dry_run: bool = False,
) -> dict[str, dict]:
    """Write every mapped sensor of a joint solution into the kit YAML, preserving the rest."""
    target = Path(target)
    yaml = YAML()
    yaml.preserve_quotes = True
    doc = yaml.load(target.read_text())
    if kit_frame not in doc:
        raise ExportError(
            f"{target}: no '{kit_frame}' key. Top-level keys: {list(doc.keys())}"
        )
    kit = doc[kit_frame]
    if anchor_child not in kit:
        raise ExportError(
            f"{target}: no '{anchor_child}' entry under '{kit_frame}' to anchor the chain. "
            f"Available children: {list(kit.keys())}"
        )
    poses = {name: np.asarray(p, dtype=float) for name, p in solution["poses"].items()}
    kinds = solution.get("kinds", {})
    entries = kit_entries(
        poses, kinds, anchor, entry_to_transform(dict(kit[anchor_child])), children
    )
    entries.pop(
        anchor_child, None
    )  # the anchor is the measured reference; never rewrite it
    if dry_run:
        return entries
    backup = target.with_suffix(target.suffix + ".bak")
    if not backup.exists():
        shutil.copy2(target, backup)
    for child, entry in entries.items():
        if child in kit:
            for key, value in entry.items():
                kit[child][key] = value
        else:
            kit[child] = entry
    with target.open("w") as f:
        yaml.dump(doc, f)
    return entries


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Export every sensor of a Constellation joint solution into an Autoware "
        "sensor_kit_calibration.yaml (patches the mapped entries, preserves the rest)."
    )
    parser.add_argument(
        "--solution",
        required=True,
        help="solution.json written by the Constellation solver",
    )
    parser.add_argument(
        "--target", required=True, help="sensor_kit_calibration.yaml to patch"
    )
    parser.add_argument(
        "--anchor",
        required=True,
        help="SENSOR=CHILD: a sensor whose kit entry already exists and anchors the chain",
    )
    parser.add_argument(
        "--map",
        action="append",
        default=[],
        metavar="SENSOR=CHILD",
        help="write SENSOR as CHILD under the kit frame (repeatable)",
    )
    parser.add_argument("--kit-frame", default=DEFAULT_KIT_FRAME)
    parser.add_argument(
        "--dry-run", action="store_true", help="print the entries, write nothing"
    )
    args = parser.parse_args(argv)
    try:
        anchor, anchor_child = _pair(args.anchor)
        children = dict(_pair(m) for m in args.map)
        if not children:
            raise ExportError("nothing to export: give at least one --map SENSOR=CHILD")
        solution = json.loads(Path(args.solution).read_text())
        entries = patch_joint(
            args.target,
            solution,
            anchor,
            anchor_child,
            children,
            args.kit_frame,
            args.dry_run,
        )
    except ExportError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    for child, entry in entries.items():
        print(f"{args.kit_frame}/{child}: {json.dumps(entry)}")
    return 0


def _pair(text: str) -> tuple[str, str]:
    if "=" not in text:
        raise ExportError(f"expected SENSOR=CHILD, got {text!r}")
    a, b = text.split("=", 1)
    return a.strip(), b.strip()


if __name__ == "__main__":
    sys.exit(main())
