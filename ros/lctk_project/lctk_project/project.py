"""What a project is: the rig, its targets, its recordings and how to calibrate them.

A project is a directory with one `lctk.yaml`, the single file the user writes. This
module reads and validates it, and imports no ROS, so the rules are testable without
a graph. Every section refuses a key nothing reads, naming the key and what the
section accepts (as the session manifest does, ADR-0006).

Design: docs/design/specs/2026-12-30-lctk-projects-design.md
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import yaml

MANIFEST_NAME = "lctk.yaml"
LOCK_NAME = "lctk.lock"
STATE_DIR = ".lctk"

SENSOR_TYPES = ("lidar", "camera")

_TOP_KEYS = {
    "name",
    "description",
    "rig",
    "targets",
    "recordings",
    "calibrate",
    "anchor",
    "export",
}
_LIDAR_KEYS = {"type", "model", "topic", "detector", "bbox"}
_CAMERA_KEYS = {"type", "topic", "max_rate_hz"}
_RECORDING_KEYS = {"bag", "live", "pipeline", "args", "topics"}
RECORDING_SOURCES = ("bag", "live", "pipeline")
_CALIBRATE_KEYS = {
    "recordings",
    "reference",
    "ptp",
    "solve_period_s",
    "min_observations",
    "final_after_idle_s",
    "playback_rate",
}


class ProjectError(Exception):
    """The project could not be found, read or validated."""


@dataclass(frozen=True)
class Sensor:
    name: str
    type: str  # "lidar" | "camera"
    model: str | None = None  # lidar profile, e.g. vlp32c
    topic: str | None = None  # only when discovery cannot decide
    detector: str | None = None  # a detector tuning file overriding the preset
    bbox: str | None = None  # a crop box, for a detector tuning in bbox mode
    max_rate_hz: float | None = None


@dataclass(frozen=True)
class Recording:
    name: str
    kind: str  # "bag" | "live" | "pipeline"
    location: str | None = None  # bag: as written, possibly data://
    topics: dict[str, str] = field(default_factory=dict)
    pipeline: str | None = None  # pipeline: <pkg>/<name>, or <name> for pipelines/
    args: dict = field(default_factory=dict)  # pipeline arguments, as written


@dataclass(frozen=True)
class CalibrateSettings:
    recordings: tuple[str, ...]
    reference: str | None = None
    ptp: tuple[str, ...] = ()
    solve_period_s: float | None = None
    min_observations: int | None = None
    final_after_idle_s: float | None = None
    # Recordings play at this speed; below 1 lets detectors on a slow host keep up.
    playback_rate: float = 1.0


@dataclass(frozen=True)
class Project:
    directory: Path
    name: str
    sensors: dict[str, Sensor]
    targets: tuple[str, ...]
    recordings: dict[str, Recording]
    calibrate: CalibrateSettings
    raw: dict  # the parsed manifest, for fingerprints
    anchor: object = None  # formats.Anchor | None
    exports: dict = field(default_factory=dict)  # format name -> formats.ExportSpec

    @property
    def manifest(self) -> Path:
        return self.directory / MANIFEST_NAME

    @property
    def lock_path(self) -> Path:
        return self.directory / LOCK_NAME

    @property
    def state_dir(self) -> Path:
        return self.directory / STATE_DIR

    @property
    def runs_dir(self) -> Path:
        return self.directory / "runs"

    def lidars(self) -> list[Sensor]:
        return [s for s in self.sensors.values() if s.type == "lidar"]

    def cameras(self) -> list[Sensor]:
        return [s for s in self.sensors.values() if s.type == "camera"]


def find_project(start: Path | None = None) -> Path:
    """The directory holding `lctk.yaml`: `start` or the nearest parent, as git does."""
    here = (start or Path.cwd()).expanduser().resolve()
    if here.is_file():
        if here.name != MANIFEST_NAME:
            raise ProjectError(f"'{here}' is not a {MANIFEST_NAME}")
        return here.parent
    for directory in (here, *here.parents):
        if (directory / MANIFEST_NAME).is_file():
            return directory
    raise ProjectError(
        f"no {MANIFEST_NAME} in '{here}' or any parent directory. "
        "Run `lctk init` to start a project, or pass --project <dir>."
    )


def _refuse_unknown(section: dict, allowed: set[str], where: str) -> None:
    unknown = sorted(set(section) - allowed)
    if unknown:
        raise ProjectError(
            f"{where}: unknown key(s) {', '.join(unknown)}; "
            f"accepted: {', '.join(sorted(allowed))}"
        )


def _mapping(value, where: str) -> dict:
    if not isinstance(value, dict):
        raise ProjectError(f"{where} must be a mapping, not {type(value).__name__}")
    return value


def _positive(value, where: str, kind=float):
    try:
        number = kind(value)
    except (TypeError, ValueError) as error:
        raise ProjectError(f"{where} must be a number, not {value!r}") from error
    if not number > 0:
        raise ProjectError(f"{where} must be > 0, not {value!r}")
    return number


def _parse_sensor(name: str, raw) -> Sensor:
    where = f"rig.{name}"
    raw = _mapping(raw, where)
    kind = raw.get("type")
    if kind not in SENSOR_TYPES:
        raise ProjectError(
            f"{where}.type must be one of {', '.join(SENSOR_TYPES)}, not {kind!r}"
        )
    _refuse_unknown(raw, _LIDAR_KEYS if kind == "lidar" else _CAMERA_KEYS, where)
    if kind == "lidar":
        model = raw.get("model")
        if model is not None and not isinstance(model, str):
            raise ProjectError(f"{where}.model must be a string")
        return Sensor(
            name=name,
            type=kind,
            model=model,
            topic=raw.get("topic"),
            detector=raw.get("detector"),
            bbox=raw.get("bbox"),
        )
    rate = raw.get("max_rate_hz")
    return Sensor(
        name=name,
        type=kind,
        topic=raw.get("topic"),
        max_rate_hz=None if rate is None else _positive(rate, f"{where}.max_rate_hz"),
    )


def _parse_recording(name: str, raw, sensors: dict[str, Sensor]) -> Recording:
    where = f"recordings.{name}"
    raw = _mapping(raw, where)
    _refuse_unknown(raw, _RECORDING_KEYS, where)
    sources = [key for key in RECORDING_SOURCES if key in raw]
    if len(sources) != 1:
        raise ProjectError(
            f"{where} must state exactly one of: {', '.join(RECORDING_SOURCES)}"
        )
    if "args" in raw and sources[0] != "pipeline":
        raise ProjectError(f"{where}.args: only a pipeline recording takes args")
    if "@" in name:
        raise ProjectError(
            f"{where}: '@' is reserved for live takes (<recording>@<time>)"
        )
    topics = _mapping(raw.get("topics", {}), f"{where}.topics")
    for sensor in topics:
        if sensor not in sensors:
            raise ProjectError(f"{where}.topics names '{sensor}', which is not in rig")
    if sources[0] == "bag":
        location = raw["bag"]
        if not isinstance(location, str) or not location:
            raise ProjectError(f"{where}.bag must be a path")
        return Recording(name=name, kind="bag", location=location, topics=dict(topics))
    if sources[0] == "pipeline":
        pipeline = raw["pipeline"]
        if not isinstance(pipeline, str) or not pipeline:
            raise ProjectError(
                f"{where}.pipeline must name a pipeline: <package>/<name>, or <name> "
                "for one in the project's pipelines/"
            )
        args = _mapping(raw.get("args") or {}, f"{where}.args")
        for arg, value in args.items():
            if isinstance(value, (dict, list)) or value is None:
                raise ProjectError(f"{where}.args.{arg} must be a single value")
        return Recording(
            name=name,
            kind="pipeline",
            pipeline=pipeline,
            args=dict(args),
            topics=dict(topics),
        )
    if raw["live"] not in ("auto", True):
        raise ProjectError(f"{where}.live must be 'auto'")
    return Recording(name=name, kind="live", topics=dict(topics))


def _parse_calibrate(
    raw, recordings: dict[str, Recording], sensors: dict[str, Sensor]
) -> CalibrateSettings:
    raw = _mapping(raw or {}, "calibrate")
    _refuse_unknown(raw, _CALIBRATE_KEYS, "calibrate")
    names = raw.get("recordings")
    if names is None:
        # One recording needs no choosing; several do, because solving a live
        # stack together with bags is rarely what is meant.
        offline = [r.name for r in recordings.values() if r.kind != "live"]
        names = offline if offline else list(recordings)
    if isinstance(names, str):
        names = [names]
    for entry in names:
        base = entry.split("@", 1)[0]
        if base not in recordings:
            raise ProjectError(f"calibrate.recordings names unknown recording '{base}'")
        if "@" in entry and recordings[base].kind != "live":
            raise ProjectError(
                f"calibrate.recordings: '{entry}' takes '@' but '{base}' is not live"
            )
    reference = raw.get("reference")
    if reference is not None and reference not in sensors:
        raise ProjectError(f"calibrate.reference '{reference}' is not in rig")
    ptp = tuple(raw.get("ptp", ()))
    for name in ptp:
        if name not in sensors:
            raise ProjectError(f"calibrate.ptp names '{name}', which is not in rig")
    return CalibrateSettings(
        recordings=tuple(names),
        reference=reference,
        ptp=ptp,
        solve_period_s=None
        if raw.get("solve_period_s") is None
        else _positive(raw["solve_period_s"], "calibrate.solve_period_s"),
        min_observations=None
        if raw.get("min_observations") is None
        else _positive(raw["min_observations"], "calibrate.min_observations", int),
        final_after_idle_s=None
        if raw.get("final_after_idle_s") is None
        else _positive(raw["final_after_idle_s"], "calibrate.final_after_idle_s"),
        playback_rate=_rate(raw.get("playback_rate", 1.0)),
    )


def _rate(value) -> float:
    rate = _positive(value, "calibrate.playback_rate")
    if rate > 10:
        raise ProjectError(f"calibrate.playback_rate must be at most 10, not {value!r}")
    return rate


def parse_project(raw: dict, directory: Path) -> Project:
    raw = _mapping(raw, MANIFEST_NAME)
    _refuse_unknown(raw, _TOP_KEYS, MANIFEST_NAME)
    rig = _mapping(raw.get("rig") or {}, "rig")
    if not rig:
        raise ProjectError("rig: declare at least one sensor")
    sensors = {name: _parse_sensor(name, value) for name, value in rig.items()}
    if not any(s.type == "lidar" for s in sensors.values()):
        raise ProjectError("rig: declare at least one lidar")
    targets = raw.get("targets")
    if isinstance(targets, str):
        targets = [targets]
    if not targets or not all(isinstance(t, str) and t for t in targets):
        raise ProjectError("targets: list at least one target id or file")
    recordings_raw = _mapping(raw.get("recordings") or {}, "recordings")
    if not recordings_raw:
        raise ProjectError("recordings: declare at least one recording")
    recordings = {
        name: _parse_recording(name, value, sensors)
        for name, value in recordings_raw.items()
    }
    calibrate = _parse_calibrate(raw.get("calibrate"), recordings, sensors)
    from . import formats

    exports = formats.parse_exports(raw.get("export"), set(sensors))
    anchor = formats.parse_anchor(raw.get("anchor"), set(sensors), exports)
    return Project(
        directory=directory,
        name=str(raw.get("name") or directory.name),
        sensors=sensors,
        targets=tuple(targets),
        recordings=recordings,
        calibrate=calibrate,
        raw=raw,
        anchor=anchor,
        exports=exports,
    )


def load_project(start: Path | None = None) -> Project:
    directory = find_project(start)
    manifest = directory / MANIFEST_NAME
    try:
        raw = yaml.safe_load(manifest.read_text(encoding="utf-8"))
    except yaml.YAMLError as error:
        raise ProjectError(f"{manifest}: not valid YAML: {error}") from error
    return parse_project(raw or {}, directory)
