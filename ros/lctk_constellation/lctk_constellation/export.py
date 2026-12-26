"""Write a joint solution: solution JSON, TF YAML, static-transform launch, URDF snippet.

Every sensor is expressed in the reference frame (the reference sensor's ``frame_id``
unless an anchor frame is given). Autoware export lives in ``lctk_autoware_export``
(``export_joint``), which reads the solution JSON written here.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from . import geometry
from .observations import Sensor
from .quality import Report
from .solve import Solution


def frame_of(sensor: Sensor) -> str:
    return sensor.frame_id or sensor.name


def solution_dict(
    solution: Solution,
    sensors: list[Sensor],
    report: Report | None = None,
    parent_frame: str | None = None,
) -> dict:
    by_name = {s.name: s for s in sensors}
    parent = parent_frame or frame_of(by_name[solution.reference])
    return {
        "format": "lctk_constellation_solution",
        "version": 1,
        "reference": solution.reference,
        "parent_frame": parent,
        "frames": {n: frame_of(by_name[n]) for n in solution.poses},
        "kinds": {n: by_name[n].kind for n in solution.poses},
        "poses": {n: np.asarray(p).tolist() for n, p in solution.poses.items()},
        "offsets_s": solution.offsets,
        "sigma_rotation_deg": solution.sigma_rotation_deg,
        "sigma_translation_m": solution.sigma_translation_m,
        "samples": len(solution.samples),
        "rejected_blocks": solution.rejected_blocks,
        "quality": None if report is None else report.as_dict(),
    }


def tf_entries(
    solution: Solution, sensors: list[Sensor], parent_frame: str | None = None
) -> list[dict]:
    by_name = {s.name: s for s in sensors}
    parent = parent_frame or frame_of(by_name[solution.reference])
    out = []
    for name in sorted(solution.poses):
        child = frame_of(by_name[name])
        if child == parent:
            continue
        t = solution.poses[name]
        q = geometry.to_quaternion(t)
        out.append(
            {
                "parent": parent,
                "child": child,
                "translation": [float(v) for v in t[:3, 3]],
                "rotation_xyzw": [float(v) for v in q],
            }
        )
    return out


def write_all(
    out_dir: str | Path,
    solution: Solution,
    sensors: list[Sensor],
    report: Report | None = None,
    parent_frame: str | None = None,
) -> dict[str, Path]:
    """Write every export format into ``out_dir``; returns the written paths."""
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    paths = {}
    data = solution_dict(solution, sensors, report, parent_frame)
    paths["solution"] = out / "solution.json"
    paths["solution"].write_text(json.dumps(data, indent=2))

    entries = tf_entries(solution, sensors, parent_frame)
    lines = [
        "# Constellation joint calibration: pose of each child frame in the parent frame",
        "transforms:",
    ]
    for e in entries:
        lines += [
            f"  - parent: {e['parent']}",
            f"    child: {e['child']}",
            f"    translation: [{', '.join(f'{v:.6f}' for v in e['translation'])}]",
            f"    rotation_xyzw: [{', '.join(f'{v:.8f}' for v in e['rotation_xyzw'])}]",
        ]
    paths["tf_yaml"] = out / "transforms.yaml"
    paths["tf_yaml"].write_text("\n".join(lines) + "\n")

    launch = [
        '"""Static transforms from a Constellation joint calibration."""',
        "",
        "from launch import LaunchDescription",
        "from launch_ros.actions import Node",
        "",
        "",
        "def generate_launch_description():",
        "    return LaunchDescription([",
    ]
    for e in entries:
        x, y, z = e["translation"]
        qx, qy, qz, qw = e["rotation_xyzw"]
        launch.append(
            '        Node(package="tf2_ros", executable="static_transform_publisher", arguments=['
            f'"--x", "{x:.6f}", "--y", "{y:.6f}", "--z", "{z:.6f}", '
            f'"--qx", "{qx:.8f}", "--qy", "{qy:.8f}", "--qz", "{qz:.8f}", "--qw", "{qw:.8f}", '
            f'"--frame-id", "{e["parent"]}", "--child-frame-id", "{e["child"]}"]),'
        )
    launch += ["    ])", ""]
    paths["launch"] = out / "static_transforms.launch.py"
    paths["launch"].write_text("\n".join(launch))

    urdf = [
        "<!-- Constellation joint calibration: fixed joints from the reference frame -->"
    ]
    name_of_frame = {frame_of(s): s.name for s in sensors}
    for e in entries:
        t = solution.poses[name_of_frame[e["child"]]]
        roll, pitch, yaw = _rpy(t[:3, :3])
        x, y, z = e["translation"]
        urdf += [
            f'<joint name="{e["parent"]}_to_{e["child"]}" type="fixed">',
            f'  <parent link="{e["parent"]}"/>',
            f'  <child link="{e["child"]}"/>',
            f'  <origin xyz="{x:.6f} {y:.6f} {z:.6f}" rpy="{roll:.8f} {pitch:.8f} {yaw:.8f}"/>',
            "</joint>",
        ]
    paths["urdf"] = out / "sensors.urdf.xacro.snippet"
    paths["urdf"].write_text("\n".join(urdf) + "\n")
    return paths


def _rpy(r: np.ndarray) -> tuple[float, float, float]:
    """URDF fixed-axis roll, pitch, yaw: ``R = Rz(yaw) Ry(pitch) Rx(roll)``."""
    sp = float(np.clip(-r[2, 0], -1.0, 1.0))
    pitch = float(np.arcsin(sp))
    if abs(sp) > 1 - 1e-12:
        return 0.0, pitch, float(np.arctan2(-r[0, 1], r[1, 1]))
    return (
        float(np.arctan2(r[2, 1], r[2, 2])),
        pitch,
        float(np.arctan2(r[1, 0], r[0, 0])),
    )
