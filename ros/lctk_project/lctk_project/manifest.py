"""Turn a project plus one resolved recording into the manifest the graph launches.

The calibration graph (`lctk_launch`'s `session.launch.py`) is unchanged: each run
writes a generated `session.yaml` into its own directory and launches that. The
generated file is derived state, so it lives in the run, never in the project.
"""

from __future__ import annotations

from itertools import combinations
from pathlib import Path

from .discovery import COMPRESSED_IMAGE, TopicInfo
from .local import LocalSettings
from .project import Project, ProjectError, Sensor

# Detector presets per lidar model, under config/board/<board>/<preset>.json5.
_PRESET_BY_MODEL = {
    "vlp32c": "velodyne",
    "vlp16": "velodyne",
    "vls128": "velodyne",
    "os1_128": "velodyne",
    "falcon_k": "seyond",
    "robin_w": "robin",
}
DEFAULT_PRESET = "velodyne"

# Profiles lctk_launch understands, for size-based target identity.
_PROFILES = {"vlp32c", "falcon_k", "robin_w", "os1_128"}

# Required by the session parser, read only by the pairwise solvers.
_SYNC = {"tolerance_ms": 50, "queue_size": 100, "drop_policy": "reject_new"}


def lctk_launch_share() -> Path:
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory("lctk_launch"))


def resolve_target(target: str, project_dir: Path, share: Path) -> Path:
    """A target id or file: the project's targets/ first, then the installed catalog."""
    candidate = Path(target).expanduser()
    if candidate.suffix in (".json5", ".json"):
        path = candidate if candidate.is_absolute() else project_dir / candidate
        if not path.is_file():
            raise ProjectError(f"target file '{path}' does not exist")
        return path
    for path in (
        project_dir / "targets" / f"{target}.json5",
        share / "config" / "targets" / f"{target}.json5",
    ):
        if path.is_file():
            return path
    catalog = sorted(p.stem for p in (share / "config" / "targets").glob("*.json5"))
    raise ProjectError(
        f"unknown target '{target}': not in targets/ nor the catalog "
        f"({', '.join(catalog)})"
    )


def detector_preset(
    target_file: Path, sensor: Sensor, project_dir: Path, share: Path
) -> Path:
    boards = share / "config" / "board"
    board = next(
        (d for d in sorted(boards.iterdir()) if target_file.stem.startswith(d.name)),
        None,
    )
    if sensor.detector:
        # A bare name is a preset for this target (velodyne_bbox, say); anything with
        # a suffix is a tuning file, absolute or relative to the project.
        if "/" not in sensor.detector and not Path(sensor.detector).suffix:
            if board is not None and (board / f"{sensor.detector}.json5").is_file():
                return board / f"{sensor.detector}.json5"
            listed = (
                ", ".join(sorted(p.stem for p in board.glob("*.json5")))
                if board is not None
                else "none"
            )
            raise ProjectError(
                f"rig.{sensor.name}.detector: no preset '{sensor.detector}' for target "
                f"'{target_file.stem}' (presets: {listed})"
            )
        path = Path(sensor.detector).expanduser()
        path = path if path.is_absolute() else project_dir / path
        if not path.is_file():
            raise ProjectError(f"rig.{sensor.name}.detector '{path}' does not exist")
        return path
    if board is None:
        raise ProjectError(
            f"no detector presets for target '{target_file.stem}'; give "
            f"rig.{sensor.name}.detector"
        )
    preset = _PRESET_BY_MODEL.get((sensor.model or "").lower(), DEFAULT_PRESET)
    path = board / f"{preset}.json5"
    if not path.is_file():
        raise ProjectError(
            f"no '{preset}' detector preset for target '{target_file.stem}'; give "
            f"rig.{sensor.name}.detector"
        )
    return path


def session_manifest(
    project: Project,
    recording_name: str,
    data: dict,
    sensors: dict[str, TopicInfo],
    output_dir: Path,
    local: LocalSettings,
    share: Path | None = None,
) -> dict:
    """The session.yaml for one recording of a project.

    `data` is the session `data:` section (`{kind: bag, path: ...}` or `{kind: live}`).
    """
    share = share or lctk_launch_share()
    missing = [s.name for s in project.sensors.values() if s.name not in sensors]
    if missing:
        raise ProjectError(
            f"recording '{recording_name}': no topic resolved for {', '.join(missing)}"
        )
    targets = [resolve_target(t, project.directory, share) for t in project.targets]
    lidars, cameras = project.lidars(), project.cameras()

    lidar_section = {}
    for sensor in lidars:
        entry = {
            "pointcloud_topic": sensors[sensor.name].topic,
            "detector_config": str(
                detector_preset(targets[0], sensor, project.directory, share)
            ),
        }
        if (sensor.model or "").lower() in _PROFILES:
            entry["profile"] = sensor.model.lower()
        if sensor.bbox:
            bbox = Path(sensor.bbox).expanduser()
            bbox = bbox if bbox.is_absolute() else project.directory / bbox
            if not bbox.is_file():
                raise ProjectError(f"rig.{sensor.name}.bbox '{bbox}' does not exist")
            entry["bbox_config"] = str(bbox)
        lidar_section[sensor.name] = entry
    camera_section = {}
    for sensor in cameras:
        info = sensors[sensor.name]
        entry = {"image_topic": info.topic}
        if info.type == COMPRESSED_IMAGE:
            entry["transport"] = "compressed"
        if sensor.max_rate_hz:
            entry["max_rate_hz"] = sensor.max_rate_hz
        camera_section[sensor.name] = entry

    # Every lidar with every camera and every other lidar: Constellation solves
    # all of them together, and a pair is what starts a detector for a target.
    names = [s.name for s in lidars]
    pairs = [[lidar, camera.name] for lidar in names for camera in cameras]
    pairs += [list(pair) for pair in combinations(names, 2)]
    if not pairs:
        raise ProjectError("rig: Constellation needs two sensors, at least one a lidar")

    markers = {}
    for target in targets:
        markers[target.stem] = {
            "target_config": str(target),
            "detector_config": lidar_section[names[0]]["detector_config"],
            "pairs": pairs,
        }

    settings = project.calibrate
    constellation = {
        "output_dir": str(output_dir),
        "review_port": local.review_port,
        "review_bind_host": local.review_bind_host,
    }
    if settings.reference:
        constellation["reference"] = settings.reference
    tf = project.exports.get("tf")
    if not (tf is not None and tf.publish):
        # Off /tf_static unless asked: a live stack publishes its own sensor TF.
        constellation["tf_topic"] = "/lctk/tf_static"
    for key in ("solve_period_s", "min_observations", "final_after_idle_s"):
        value = getattr(settings, key)
        if value is not None:
            constellation[key] = value

    return {
        "name": f"{project.name}/{recording_name}",
        "description": f"Generated by lctk for recording '{recording_name}'.",
        "solver_mode": "constellation",
        "data": data,
        "devices": {
            "lidars": lidar_section,
            **({"cameras": camera_section} if camera_section else {}),
        },
        "markers": markers,
        "sync": dict(_SYNC),
        "constellation": constellation,
    }
