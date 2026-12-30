"""`lctk.lock`: what the tool resolved, written by the tool and committed.

It records, per recording, which topic, type and frame each sensor resolved to and
a fingerprint of the data, so a changed recording or a moved topic shows up as a
diff. It never records runs: runs are not committed, and a lock that changed on
every run would hide the changes that matter.
"""

from __future__ import annotations

from pathlib import Path

import yaml

from .discovery import TopicInfo
from .project import ProjectError

LOCK_VERSION = 1
_HEADER = "# Written by lctk; do not edit. Commit it: it records what lctk resolved.\n"


def read_lock(path: Path) -> dict:
    if not path.is_file():
        return {"version": LOCK_VERSION, "recordings": {}}
    try:
        lock = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    except yaml.YAMLError as error:
        raise ProjectError(f"{path}: not valid YAML: {error}") from error
    if lock.get("version") != LOCK_VERSION:
        raise ProjectError(
            f"{path}: lock version {lock.get('version')!r}, expected {LOCK_VERSION}. "
            "Delete it; lctk will write it again."
        )
    lock.setdefault("recordings", {})
    return lock


def write_lock(path: Path, lock: dict) -> bool:
    """Write the lock if it changed; return whether it did."""
    text = _HEADER + yaml.safe_dump(lock, sort_keys=True, default_flow_style=False)
    if path.is_file() and path.read_text(encoding="utf-8") == text:
        return False
    tmp = path.with_suffix(".lock.tmp")
    tmp.write_text(text, encoding="utf-8")
    tmp.replace(path)
    return True


def recording_entry(
    source: str,
    location: str | None,
    fingerprint: str | None,
    sensors: dict[str, TopicInfo],
    extra: dict | None = None,
) -> dict:
    """One recording's lock entry; `extra` adds source-specific facts (a pipeline's)."""
    entry: dict = {
        "source": source,
        "sensors": {
            name: {
                "topic": info.topic,
                "type": info.type,
                **({"frame_id": info.frame_id} if info.frame_id else {}),
            }
            for name, info in sorted(sensors.items())
        },
    }
    if location is not None:
        entry["location"] = location
    if fingerprint is not None:
        entry["fingerprint"] = fingerprint
    if extra:
        entry.update(extra)
    return entry


def sensors_from_entry(entry: dict) -> dict[str, TopicInfo]:
    return {
        name: TopicInfo(topic=s["topic"], type=s["type"], frame_id=s.get("frame_id"))
        for name, s in entry.get("sensors", {}).items()
    }
