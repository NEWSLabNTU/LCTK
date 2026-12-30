"""Resolve a project's recordings: where the data is, and which topic is which sensor.

Resolution reads a bag's metadata and the first message of each sensor topic, or a
running graph, and records the outcome in `lctk.lock`. A bag's discovered topics are
cached under `.lctk/cache/discovery/` by fingerprint, so an unchanged bag is not read
twice; matching runs every time, because it also depends on what `lctk.yaml` states.

A pipeline recording resolves to its cache entry, `.lctk/cache/pipelines/<key>/`,
a bag recorded from the pipeline's output. Until that exists the recording needs
preprocessing, and only the pipeline itself (descriptor, arguments, input files,
driver packages) can be checked.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import yaml

from . import discovery
from .discovery import TopicInfo
from .local import LocalSettings, resolve_data_path
from .lock import recording_entry
from .pipelines import (
    TIME_MEANING,
    BoundArgs,
    Descriptor,
    FileHasher,
    ament_prefixes,
    bind_args,
    cache_key,
    find_pipeline,
    missing_depends,
)
from .project import STATE_DIR, Project, ProjectError, Recording

TAKES_DIR = "takes"
PIPELINES_CACHE = "pipelines"


@dataclass
class PipelineJob:
    """What preprocessing one pipeline recording means, and where its output goes."""

    recording: Recording
    descriptor: Descriptor
    bound: BoundArgs
    inputs: dict[str, str]  # file argument -> sha256
    key: str
    cache: Path  # .lctk/cache/pipelines/<key>/, a bag once preprocessed

    @property
    def location(self) -> str:
        return f"{STATE_DIR}/cache/{PIPELINES_CACHE}/{self.key}"

    def lock_facts(self) -> dict:
        return {
            "pipeline": self.descriptor.name,
            "pipeline_version": self.descriptor.version,
            "args": {k: self.recording.args[k] for k in sorted(self.recording.args)},
            "inputs": dict(sorted(self.inputs.items())),
            "cache_key": self.key,
        }


@dataclass
class Resolved:
    name: str  # as listed in calibrate.recordings, e.g. walk1 or live@2027-...
    # "bag" | "live" | "pipeline". A preprocessed pipeline recording is a "bag"
    # (that is what the graph plays) with its `job` kept for the lock.
    kind: str
    bag: Path | None = None
    location: str | None = None
    fingerprint: str | None = None
    sensors: dict[str, TopicInfo] = field(default_factory=dict)
    gaps: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    job: PipelineJob | None = None

    @property
    def needs_preprocess(self) -> bool:
        return self.kind == "pipeline"

    def lock_entry(self) -> dict:
        source = "pipeline" if self.job is not None else self.kind
        extra = self.job.lock_facts() if self.job is not None else None
        return recording_entry(
            source, self.location, self.fingerprint, self.sensors, extra
        )


def pipelines_cache(project: Project) -> Path:
    return project.state_dir / "cache" / PIPELINES_CACHE


def takes_dir(project: Project) -> Path:
    return project.state_dir / "cache" / TAKES_DIR


def list_takes(project: Project, recording: str) -> list[Path]:
    """Recorded takes of a live recording, oldest first."""
    root = takes_dir(project)
    if not root.is_dir():
        return []
    return sorted(
        p for p in root.iterdir() if p.name.startswith(f"{recording}@") and p.is_dir()
    )


def _cached_bag_topics(
    project: Project, bag: Path, fingerprint: str
) -> dict[str, TopicInfo]:
    cache = project.state_dir / "cache" / "discovery"
    path = cache / f"{fingerprint.split(':', 1)[1]}.yaml"
    if path.is_file():
        raw = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        return {
            name: TopicInfo(topic=name, type=t["type"], frame_id=t.get("frame_id"))
            for name, t in raw.items()
        }
    topics = discovery.discover_bag(bag)
    cache.mkdir(parents=True, exist_ok=True)
    path.write_text(
        yaml.safe_dump(
            {
                name: {
                    "type": t.type,
                    **({"frame_id": t.frame_id} if t.frame_id else {}),
                }
                for name, t in topics.items()
            }
        ),
        encoding="utf-8",
    )
    return topics


def resolve_bag(
    project: Project, name: str, recording: Recording, bag: Path, location: str | None
) -> Resolved:
    if not bag.exists():
        return Resolved(
            name=name,
            kind="bag",
            bag=bag,
            location=location,
            gaps=[f"{name}: no recording at '{bag}'"],
        )
    fingerprint = discovery.bag_fingerprint(bag)
    topics = _cached_bag_topics(project, bag, fingerprint)
    sensors, gaps = discovery.match_sensors(
        list(project.sensors.values()), topics, recording.topics
    )
    return Resolved(
        name=name,
        kind="bag",
        bag=bag,
        location=location,
        fingerprint=fingerprint,
        sensors=sensors,
        gaps=[f"{name}: {gap}" for gap in gaps],
    )


def resolve_live(
    project: Project, recording: Recording, seconds: float = 3.0
) -> Resolved:
    topics = discovery.discover_live(seconds)
    sensors, gaps = discovery.match_sensors(
        list(project.sensors.values()), topics, recording.topics
    )
    if not any(t.type in (discovery.POINT_CLOUD,) for t in topics.values()):
        gaps = [
            (
                "no sensor topics in the running graph: start the stack (and check "
                "ROS_DOMAIN_ID) before a live run"
            )
        ]
    return Resolved(
        name=recording.name,
        kind="live",
        sensors=sensors,
        gaps=[f"{recording.name}: {gap}" for gap in gaps],
    )


def _time_warning(name: str, descriptor: Descriptor) -> list[str]:
    if descriptor.time == "absolute":
        return []
    note = f" {descriptor.time_note.strip()}" if descriptor.time_note else ""
    meaning = TIME_MEANING[descriptor.time]
    warning = (
        f"{name}: time is '{descriptor.time}' ({meaning}). The solve's clock-offset "
        f"estimate corrects an offset only within the board's motion.{note}"
    )
    return [warning]


def resolve_pipeline(
    project: Project,
    local: LocalSettings,
    recording: Recording,
    prefixes: list[Path] | None = None,
) -> Resolved:
    """A pipeline recording: its cached bag if preprocessed, else what preprocessing needs."""
    name = recording.name
    prefixes = ament_prefixes() if prefixes is None else prefixes
    try:
        descriptor = find_pipeline(recording.pipeline, project.directory, prefixes)
    except ProjectError as error:
        return Resolved(name=name, kind="pipeline", gaps=[f"{name}: {error}"])
    warnings = _time_warning(name, descriptor)
    bound = bind_args(
        descriptor,
        recording.args,
        lambda text: resolve_data_path(text, project.directory, local),
    )
    if bound.gaps:
        return Resolved(
            name=name,
            kind="pipeline",
            gaps=[f"{name}: {gap}" for gap in bound.gaps],
            warnings=warnings,
        )
    hasher = FileHasher(project.state_dir / "cache" / "hashes.json")
    inputs = {arg: hasher.hash(path) for arg, path in sorted(bound.files.items())}
    hasher.save()
    key = cache_key(descriptor, bound, inputs)
    job = PipelineJob(
        recording=recording,
        descriptor=descriptor,
        bound=bound,
        inputs=inputs,
        key=key,
        cache=pipelines_cache(project) / key,
    )
    if (job.cache / "metadata.yaml").is_file():
        resolved = resolve_bag(project, name, recording, job.cache, job.location)
        resolved.job = job
        resolved.warnings = warnings
        return resolved
    # Driver packages matter only while there is preprocessing left to do.
    return Resolved(
        name=name,
        kind="pipeline",
        bag=job.cache,
        location=job.location,
        job=job,
        gaps=[f"{name}: {gap}" for gap in missing_depends(descriptor, prefixes)],
        warnings=warnings,
    )


def resolve_one(
    project: Project, local: LocalSettings, name: str, *, live: bool = True
) -> Resolved:
    """Resolve one entry of calibrate.recordings (a recording or a live take)."""
    base, _, take = name.partition("@")
    if base not in project.recordings:
        raise ProjectError(f"unknown recording '{base}'")
    recording = project.recordings[base]
    if recording.kind == "bag":
        bag = resolve_data_path(recording.location, project.directory, local)
        return resolve_bag(project, name, recording, bag, recording.location)
    if recording.kind == "pipeline":
        return resolve_pipeline(project, local, recording)
    if not take:
        if not live:
            return Resolved(name=name, kind="live")
        return resolve_live(project, recording)
    takes = list_takes(project, base)
    if not takes:
        return Resolved(
            name=name,
            kind="bag",
            gaps=[f"{name}: '{base}' has no recorded takes yet; run it live first"],
        )
    if take == "latest":
        path = takes[-1]
    else:
        path = takes_dir(project) / name
        if not path.is_dir():
            listed = ", ".join(p.name for p in takes)
            return Resolved(
                name=name, kind="bag", gaps=[f"{name}: no such take ({listed})"]
            )
    resolved = resolve_bag(project, path.name, recording, path, None)
    resolved.location = f".lctk/cache/{TAKES_DIR}/{path.name}"
    return resolved
