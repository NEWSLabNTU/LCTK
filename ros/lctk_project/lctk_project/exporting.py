"""Write a run's solution to every `export:` entry, and record what was written.

`lctk.lock` keeps, per export, the file, the sha256 of what lctk wrote and the run it
came from, so a committed export can be traced to its run.
"""

from __future__ import annotations

import json
from pathlib import Path

from . import formats
from .lock import read_lock, write_lock
from .project import Project, ProjectError


def resolve_path(project: Project):
    def resolve(path: str) -> Path:
        candidate = Path(path).expanduser()
        return candidate if candidate.is_absolute() else project.directory / candidate

    return resolve


def render_all(project: Project, run: Path) -> list[formats.Rendered]:
    path = run / "solution.json"
    if not path.is_file():
        raise ProjectError(f"{run}: no solution.json to export")
    solution = json.loads(path.read_text(encoding="utf-8"))
    resolve = resolve_path(project)
    parent, pose = None, None
    if project.anchor is not None:
        parent, pose = formats.anchor_pose(
            project.anchor,
            project.exports,
            solution["frames"],
            solution.get("kinds", {}),
            resolve,
        )
    placed = formats.place(solution, project.anchor, pose, parent)
    return [
        formats.render(placed, spec, resolve(spec.file), project.anchor)
        for spec in project.exports.values()
    ]


def describe(rendered: formats.Rendered, project: Project) -> list[str]:
    try:
        where = rendered.path.relative_to(project.directory)
    except ValueError:
        where = rendered.path
    state = "up to date" if rendered.unchanged() else "would change"
    lines = [f"  {rendered.spec.format} -> {where}: {state}"]
    if not rendered.unchanged():
        lines += [f"    {change.describe()}" for change in rendered.changes]
    return lines


def export_all(project: Project, run: Path) -> list[tuple[formats.Rendered, bool]]:
    if not project.exports:
        return []
    results = []
    lock = read_lock(project.lock_path)
    exports = lock.setdefault("exports", {})
    for rendered in render_all(project, run):
        written = formats.write(rendered)
        results.append((rendered, written))
        exports[rendered.spec.format] = {
            "file": rendered.spec.file,
            "sha256": rendered.sha256,
            "run": run.name,
        }
    write_lock(project.lock_path, lock)
    return results
