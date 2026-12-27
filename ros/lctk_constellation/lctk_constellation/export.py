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
        "sigma_offset_s": solution.sigma_offset_s,
        "samples": len(solution.samples),
        "rejected_blocks": solution.rejected_blocks,
        "noise": (solution.stats or {}).get("noise"),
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
    paths["report"] = out / "report.md"
    paths["report"].write_text(report_markdown(solution, sensors, report))
    return paths


# A clock offset with a 1-sigma above this is reported as weakly observed. Errors stay
# within about 3 sigma in simulation, so this keeps the worst case near 15 ms.
WEAK_OFFSET_SIGMA_S = 0.005


def weak_offsets(solution: Solution, sensors: dict | None = None) -> dict[str, float]:
    """Sensors whose clock offset is estimated (not PTP) but weakly observed."""
    return {
        name: sigma
        for name, sigma in solution.sigma_offset_s.items()
        if name != solution.reference
        and sigma > WEAK_OFFSET_SIGMA_S
        and not (sensors and sensors[name].ptp)
    }


def _weak_offset_lines(solution: Solution, by_name: dict) -> list[str]:
    weak = weak_offsets(solution, by_name)
    if not weak:
        return []
    names = ", ".join(f"`{n}` ({s * 1000:.1f} ms)" for n, s in sorted(weak.items()))
    return [
        "",
        (
            f"**Weakly observed clock offsets:** {names}. Expect errors up to three "
            "times the sigma. Vary the board's speed (stop, start, change direction) "
            "while these sensors see it, or synchronise them with PTP."
        ),
    ]


def _noise_lines(solution: Solution) -> list[str]:
    """The noise each sensor was weighted by, as measured from its residuals (#152)."""
    noise = solution.stats.get("noise") if solution.stats else None
    if not noise or not (noise.get("lidar") or noise.get("pixel")):
        return []
    inflation = noise.get("inflation", {})
    lines = [
        "",
        "## Measured noise",
        "",
        "| sensor | centre across rings | along rings | depth | normal tilt across / along | correlation inflation |",
        "|---|---|---|---|---|---|",
    ]
    for name, n in sorted(noise.get("lidar", {}).items()):
        lines.append(
            f"| {name} | {n['across_m'] * 1000:.1f} mm | {n['along_m'] * 1000:.1f} mm "
            f"| {n['depth_m'] * 1000:.1f} mm "
            f"| {np.degrees(n['tilt_across']):.2f} / {np.degrees(n['tilt_along']):.2f} deg "
            f"| {inflation.get(name, float('nan')):.1f} |"
        )
    for name, px in sorted(noise.get("pixel", {}).items()):
        lines.append(
            f"| {name} | {px:.2f} px (corners) | | | | {inflation.get(name, float('nan')):.1f} |"
        )
    lines += [
        "",
        (
            "Each sensor's noise is measured from its own residuals after a first solve, "
            "then the solve is repeated with it. In-plane centre noise is quoted at the "
            "sensor's median range and scales with range. Correlation inflation is how "
            "many samples count as one independent one, from how long residuals persist; "
            "the sigmas above already include it. A bias that stays constant over the "
            "whole session (a sparse LiDAR on a straight walk) is absorbed by the "
            "extrinsic and does not show here: vary the walk."
        ),
    ]
    return lines


def _identity_lines(solution: Solution) -> list[str]:
    """One line on board identity, when several targets were claimed."""
    ident = solution.stats.get("identity") if solution.stats else None
    if not ident or not ident.get("tracks"):
        return []
    line = (
        f"Board identity: {ident['decided']} of {ident['tracks']} LiDAR tracks labelled, "
        f"{ident['dropped_claims']} competing or undecided claims dropped."
    )
    if ident.get("ambiguous"):
        line += (
            f" {ident['ambiguous']} tracks stayed undecided (boards that fit alike, or "
            "conflicts near a crossing); their detections were not used."
        )
    return ["", line]


def report_markdown(
    solution: Solution, sensors: list[Sensor], report: Report | None
) -> str:
    """A readable account of the solve: poses, offsets, uncertainty, coverage, checks."""
    by_name = {s.name: s for s in sensors}
    lines = [
        "# Constellation calibration report",
        "",
        (
            f"Reference: `{solution.reference}` ({frame_of(by_name[solution.reference])}). "
            f"{len(solution.samples)} joint samples, {solution.rejected_blocks} residual "
            "blocks rejected as outliers."
        ),
        *_identity_lines(solution),
        "",
        "## Sensors",
        "",
        "| sensor | kind | x | y | z | roll | pitch | yaw | clock offset | sigma offset | sigma rot | sigma trans | residual RMS |",
        "|---|---|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    rms = {} if report is None else report.sensor_rms
    for name in sorted(solution.poses):
        t = solution.poses[name]
        roll, pitch, yaw = (np.degrees(v) for v in _rpy(t[:3, :3]))
        lines.append(
            f"| {name} | {by_name[name].kind} | {t[0, 3]:+.4f} | {t[1, 3]:+.4f} | {t[2, 3]:+.4f} "
            f"| {roll:+.3f} | {pitch:+.3f} | {yaw:+.3f} "
            f"| {solution.offsets.get(name, 0.0) * 1000:+.1f} ms "
            f"| {solution.sigma_offset_s.get(name, 0.0) * 1000:.1f} ms "
            f"| {solution.sigma_rotation_deg.get(name, 0.0):.3f} deg "
            f"| {solution.sigma_translation_m.get(name, 0.0) * 1000:.1f} mm "
            f"| {rms.get(name, float('nan')):.2f} |"
        )
    lines += [
        "",
        (
            "Positions in metres and angles in degrees (URDF roll, pitch, yaw), each sensor "
            "in the reference frame. Residual RMS is in units of the noise model's sigma: "
            "about 1 means the data fit as well as the noise allows. Sigma offset is "
            "relative to the reference clock and already includes what the offset "
            "trades against (mostly translation along the walk)."
        ),
        *_weak_offset_lines(solution, by_name),
        *_noise_lines(solution),
    ]
    if report is not None:
        lines += [
            "",
            "## Coverage per edge",
            "",
            "| edge | samples | residual RMS | position spread (m) | normal spread (deg) | warning |",
            "|---|---|---|---|---|---|",
        ]
        for e in report.edges:
            spread = " / ".join(f"{v:.2f}" for v in e.position_spread_m)
            normals = " / ".join(f"{v:.1f}" for v in e.normal_spread_deg)
            lines.append(
                f"| {e.a} - {e.b} | {e.samples} | {e.rms_a:.2f} / {e.rms_b:.2f} | {spread} "
                f"| {normals} | {'; '.join(e.degenerate) or 'ok'} |"
            )
        if report.loops:
            lines += [
                "",
                "## Loop closure of the pairwise estimates",
                "",
                "| loop | rotation | translation |",
                "|---|---|---|",
            ]
            lines += [
                f"| {' - '.join(lp.cycle)} | {lp.rotation_deg:.3f} deg | {lp.translation_m * 1000:.1f} mm |"
                for lp in report.loops
            ]
        if report.stability is not None:
            st = report.stability
            lines += ["", "## Stability between the two halves of the session", ""]
            lines += [
                f"- {n}: {st.rotation_deg[n]:.3f} deg, {st.translation_m[n] * 1000:.1f} mm"
                for n in sorted(st.rotation_deg)
            ]
            if st.moved:
                lines.append(
                    f"- moved: {', '.join(st.moved)}"
                    + (f" ({st.note})" if st.note else "")
                )
            elif st.note:
                lines.append(f"- {st.note}")
            else:
                lines.append("- no sensor moved")
        if report.held_out_rms:
            lines += ["", "## Held-out residual RMS", ""]
            lines += [f"- {n}: {v:.2f}" for n, v in sorted(report.held_out_rms.items())]
    return "\n".join(lines) + "\n"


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
