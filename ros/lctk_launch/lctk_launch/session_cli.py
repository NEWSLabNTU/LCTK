"""`ros2 run lctk_launch lctk_session` -- list, check and scaffold sessions.

Everything here is available without `just`; the justfile only adds name lookup
and this repo's usual defaults.
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import sys
from pathlib import Path

import yaml

from lctk_launch.session import (
    MANIFEST_NAME,
    SessionError,
    bag_topics,
    parse_data,
    resolve_config_path,
    resolve_session,
)


def _print_identity_ranges(pipeline) -> None:
    """For each pair of targets LiDARs observe, the range up to which each LiDAR tells
    them apart (#3)."""
    from lctk_launch.board_identity import distinguishable_range_m

    for pair in pipeline.target_pairs:
        print(f"  targets {pair.a} / {pair.b}: {pair.reason}")
        for name, lidar in pipeline.lidars.items():
            if lidar.resolution_deg is None:
                print(f"    {name}: no profile; set `profile:` to see its range")
            else:
                metres = distinguishable_range_m(pair.gap_m, lidar.resolution_deg)
                print(f"    {name}: distinguishable up to {metres:.1f} m")


def _print_calibration(parser, pipeline, has_constellation: bool) -> None:
    """What the run will calibrate: markers and their targets, pairs, and Constellation.

    These are the facts to confirm before a long run, and the ones a typo in a
    manifest changes without any error: a device left out of every pair is simply
    never calibrated.
    """
    for name, marker in parser.markers.items():
        identity = marker.target_identity
        print(
            f"  marker {name}: target {Path(marker.target_config).name} "
            f"({identity.target_id} rev {identity.revision}, "
            f"{identity.semantic_sha256[:12]})"
        )
        for pair in parser.calibration_pairs:
            if pair.marker == name:
                print(f"    pair {pair.device1} <-> {pair.device2}")
    paired = {
        device
        for pair in parser.calibration_pairs
        for device in (pair.device1, pair.device2)
    }
    for device in [*pipeline.lidars, *pipeline.cameras]:
        if device not in paired:
            print(
                f"  warning: {device} is in no pair, so nothing will calibrate it; "
                "add it to a marker's `pairs:`"
            )
    if not has_constellation:
        return

    from lctk_launch.node_plan import constellation_graph

    graph = constellation_graph(pipeline)
    sensors = sorted(
        [lidar["name"] for lidar in graph["lidars"]]
        + [camera["name"] for camera in graph["cameras"]]
    )
    settings = pipeline.constellation
    if settings.reference:
        reference = settings.reference
    elif sensors:
        reference = f"{min(sensors)} (unset; the first sensor by name)"
    else:
        reference = "(unset)"
    output_dir = settings.output_dir or (
        f"{graph['output_dir']} (unset; relative to the working directory)"
    )
    print("  constellation:")
    print(f"    reference:   {reference}")
    print(f"    output_dir:  {output_dir}")
    print(f"    solve every: {settings.solve_period_s:g} s")
    print(f"    graph:       {', '.join(sensors) or '(no sensors)'}")
    if settings.reference and settings.reference not in sensors:
        print(
            f"  warning: constellation.reference {settings.reference} has no "
            "detector in the graph; the solver will refuse it"
        )


def _sensor_topics(pipeline) -> dict[str, str]:
    """Every sensor topic the session reads, with its message type."""
    from lctk_launch.config_parser import base_image_topic

    topics = {
        lidar.pointcloud_topic: "sensor_msgs/msg/PointCloud2"
        for lidar in pipeline.lidars.values()
    }
    for camera in pipeline.cameras.values():
        kind = "CompressedImage" if camera.transport == "compressed" else "Image"
        topics[camera.image_topic] = f"sensor_msgs/msg/{kind}"
        base = base_image_topic(camera.image_topic)
        topics[f"{base.rsplit('/', 1)[0]}/camera_info"] = "sensor_msgs/msg/CameraInfo"
    return topics


def _report_stamps(samples: dict) -> bool:
    from lctk_launch.stamp_check import StampLimits, analyze

    ok = True
    for topic, (received, stamps) in sorted(samples.items()):
        result = analyze(topic, received, stamps, StampLimits())
        status = "ok" if not result.problems else "FAIL"
        print(
            f"  stamps {status:4s} {topic}: {result.samples} msgs, median latency "
            f"{result.median_latency_s * 1000:.1f} ms, drift {result.drift * 1000:+.2f} ms/s"
        )
        for problem in result.problems:
            print(f"         {problem}")
        ok &= not result.problems
    return ok


def _check(spec: str, stamps: bool = False, seconds: float = 5.0) -> int:
    """Resolve everything a run needs and report it, without starting a graph."""
    try:
        session = resolve_session(spec)
        manifest = yaml.safe_load(session.manifest.read_text(encoding="utf-8"))
        source = parse_data(manifest.get("data"), session.directory)

        from lctk_launch.config_parser import CalibrationConfigParser

        # The parser, not `parse_config`, because the markers and pairs `check`
        # reports live on it rather than on the PipelineConfig it returns.
        parser = CalibrationConfigParser(str(session.manifest))
        pipeline = parser.parse()
    except (SessionError, ValueError, OSError) as error:
        print(f"FAIL {spec}: {error}", file=sys.stderr)
        return 1

    print(f"session:  {session.directory}")
    print(f"manifest: {session.manifest}")
    print(f"data:     {source.kind} {source.directory or source.path or '(live)'}")
    for name, lidar in pipeline.lidars.items():
        print(
            f"  lidar  {name}: {lidar.pointcloud_topic}  "
            "frame: sensor message header at runtime"
        )
    for name, camera in pipeline.cameras.items():
        print(
            f"  camera {name}: {camera.image_topic}  "
            "frame: sensor message header at runtime"
        )
    if source.kind == "bag":
        print(f"  bag records: {', '.join(bag_topics(source.path))}")
    _print_calibration(parser, pipeline, "constellation" in manifest)
    _print_identity_ranges(pipeline)
    # A recording's stamps are always checked: it is cheap and offline. A live rig's
    # only on request, since it listens for `seconds`.
    stamps_ok = True
    if source.kind == "bag":
        from lctk_launch.stamp_check import from_bag

        stamps_ok = _report_stamps(
            from_bag(source.path, list(_sensor_topics(pipeline)))
        )
    elif stamps:
        from lctk_launch.stamp_check import from_live

        stamps_ok = _report_stamps(from_live(_sensor_topics(pipeline), seconds))
    if not stamps_ok:
        print(
            "FAIL: stamp problems above; fix clock sync before calibrating",
            file=sys.stderr,
        )
        return 1
    print("OK")
    return 0


def _default_roots() -> list[Path]:
    """Where to look for sessions when no directory is given.

    The installed share directory is best-effort: this is a discovery helper, and
    an unbuilt or unsourced workspace is a reason to list fewer roots, not to
    fail. So the lookup swallows whatever ament raises rather than naming a
    growing list of import- and index-time failures.
    """
    roots = [Path.cwd() / "sessions"]
    try:
        from ament_index_python.packages import get_package_share_directory

        roots.append(Path(get_package_share_directory("lctk_launch")) / "sessions")
    except Exception:  # noqa: BLE001,S110 - see the docstring above
        pass
    return roots


def _summarize(directory: Path) -> tuple[str, str, str]:
    """A session's data kind, whether its data is here, and its description's first line.

    Read lightly -- `yaml.safe_load` and `$(session-dir)` only -- because `list` is a
    discovery helper: the full parser loads every Target Definition and refuses a
    session whose recording is absent, which is precisely the session a listing
    should still show, marked missing.
    """
    try:
        manifest = yaml.safe_load(
            (directory / MANIFEST_NAME).read_text(encoding="utf-8")
        )
    except (OSError, yaml.YAMLError) as error:
        return "?", "-", f"unreadable manifest: {error}".splitlines()[0]
    if not isinstance(manifest, dict):
        return "?", "-", "manifest is not a mapping"
    description = str(manifest.get("description") or "").strip()
    first_line = description.splitlines()[0] if description else ""
    data = manifest.get("data")
    if not isinstance(data, dict):
        return "none", "-", first_line
    kind = str(data.get("kind", "?"))
    key = {"bag": "path", "pcap_avi": "dir"}.get(kind)
    if key is None:
        return kind, "-", first_line
    try:
        path = Path(resolve_config_path(str(data.get(key, "")), directory))
    except (SessionError, ValueError, ImportError):
        # An unresolvable $(find-pkg-share ...) means the data cannot be found.
        return kind, "missing", first_line
    present = (path / "metadata.yaml").is_file() if kind == "bag" else path.is_dir()
    return kind, "present" if present else "missing", first_line


# Columns for `list`: fits a 120-column terminal with the description truncated.
_LIST_WIDTH = 120
_NAME_WIDTH = 32


def _list(directories: list[str]) -> int:
    """List every session under the given roots, each one once.

    `--symlink-install` creates a real directory in the share and symlinks the
    files inside it, so the two default roots would otherwise report every shipped
    session twice and imply there are two of it. Deduplicating on the resolved
    *directory* does not collapse them -- only the manifest is a symlink -- so
    that is what identifies a session here.
    """
    roots = [Path(d) for d in directories] or _default_roots()
    seen: set[Path] = set()
    for root in roots:
        if not root.is_dir():
            continue
        rows = []
        for child in sorted(root.iterdir()):
            if not (child / MANIFEST_NAME).is_file():
                continue
            resolved = (child / MANIFEST_NAME).resolve()
            if resolved in seen:
                continue
            seen.add(resolved)
            rows.append((child.name, *_summarize(child)))
        if not rows:
            continue
        print(f"{root}:")
        name_width = min(max(len(row[0]) for row in rows), _NAME_WIDTH)
        for name, kind, presence, description in rows:
            line = f"  {name:{name_width}s}  {kind:8s} {presence:7s}  {description}"
            if len(line) > _LIST_WIDTH:
                line = line[: _LIST_WIDTH - 3] + "..."
            print(line)
    return 0


def _template_data_path(manifest: dict, session_dir: Path) -> tuple[str, Path] | None:
    """The `data:` key naming a recording, and where it points, if it lies in the session.

    Read lexically -- `$(session-dir)` substituted, no symlink followed -- because the
    question is whether copying the template's directory would copy the recording,
    and a `bag` symlinked into the session is exactly the case that must not be.
    """
    data = manifest.get("data")
    if not isinstance(data, dict):
        return None
    key = {"bag": "path", "pcap_avi": "dir"}.get(data.get("kind"))
    if key is None or not isinstance(data.get(key), str):
        return None
    raw = data[key].replace("$(session-dir)", str(session_dir))
    if "$(" in raw:
        return None  # $(find-pkg-share ...): outside the session by construction
    path = Path(os.path.normpath(session_dir / raw))
    if not path.is_relative_to(session_dir):
        return None
    return f"data.{key}", path


# Never copied from a template's top level: `out/` holds the template's results,
# and its README describes the template's rig, not the new one.
_NOT_COPIED = ("out", "README.md")

_COPIED_NOTE = "(Copied from template {template}; describe this session here.)"


def _retitle_manifest(text: str, name: str, template: str) -> str:
    """Set top-level `name:` and mark `description:` as the template's, editing text.

    A text edit rather than a YAML round trip, because `yaml.safe_dump` drops every
    comment and the shipped manifests explain themselves in comments.
    """
    lines = text.splitlines(keepends=True)
    note = _COPIED_NOTE.format(template=template)
    name_line = f"name: {name}\n"
    for index, line in enumerate(lines):
        if re.match(r"name\s*:", line):
            lines[index] = name_line
            break
    else:
        lines.insert(0, name_line)

    for index, line in enumerate(lines):
        match = re.match(r"description\s*:\s*(.*?)\s*$", line)
        if not match:
            continue
        value = match.group(1)
        if value[:1] in (">", "|"):
            # Block scalar: the note becomes its first paragraph, indented like
            # the body that follows.
            body = next((ln for ln in lines[index + 1 :] if ln.strip()), "  ")
            indent = body[: len(body) - len(body.lstrip())] or "  "
            lines[index + 1 : index + 1] = [f"{indent}{note}\n", "\n"]
        else:
            old = yaml.safe_load(value) if value else ""
            block = ["description: >\n", f"  {note}\n"]
            if old:
                block += ["\n", f"  {old}\n"]
            lines[index : index + 1] = block
        break
    return "".join(lines)


def _new(target: str, template: str) -> int:
    """Scaffold a session from a template, without the template's data or identity.

    `copytree` follows symlinks, and every bag session is set up by symlinking a
    field recording into it, so a plain copy duplicated gigabytes. What is left out
    is said, so the user knows what to point at their own recording.
    """
    destination = Path(target).expanduser()
    if destination.exists():
        print(f"{destination} already exists", file=sys.stderr)
        return 1
    try:
        source = resolve_session(template)
        text = source.manifest.read_text(encoding="utf-8")
        manifest = yaml.safe_load(text) or {}
    except (SessionError, OSError, yaml.YAMLError) as error:
        print(str(error), file=sys.stderr)
        return 1

    data = _template_data_path(manifest, source.directory)
    left_out: list[str] = []

    def ignore(directory: str, names: list[str]) -> set[str]:
        skipped = set()
        for name in names:
            path = Path(directory) / name
            relative = path.relative_to(source.directory)
            if data is not None and path == data[1]:
                left_out.append(f"{relative} (the recording {data[0]} names)")
            elif path.is_symlink() and not path.exists():
                left_out.append(f"{relative} (dangling symlink)")
            elif path.is_symlink() and path.is_dir():
                left_out.append(f"{relative} (symlink to {path.resolve()})")
            elif not (Path(directory) == source.directory and name in _NOT_COPIED):
                continue
            skipped.add(name)
        return skipped

    shutil.copytree(source.directory, destination, ignore=ignore)
    (destination / "out").mkdir(exist_ok=True)

    retitled = _retitle_manifest(text, destination.name, source.directory.name)
    check = yaml.safe_load(retitled) or {}
    if check.get("name") == destination.name and (
        "description" not in manifest
        or str(check.get("description", "")).startswith("(Copied from template")
    ):
        (destination / MANIFEST_NAME).write_text(retitled, encoding="utf-8")
    else:
        print(
            f"warning: could not rewrite name/description in {MANIFEST_NAME}; "
            "they are still the template's, edit them by hand",
            file=sys.stderr,
        )
    (destination / "README.md").write_text(
        f"# {destination.name}\n\n"
        f"Scaffolded from the `{source.directory.name}` session "
        f"({source.directory}).\n\n"
        "Describe the rig, the recording and how to obtain it here.\n",
        encoding="utf-8",
    )

    print(f"created {destination} from {source.directory}")
    for item in left_out:
        print(f"  left out: {item}")
    if data is not None:
        print(
            f"  point {data[0]} in {destination / MANIFEST_NAME} at your own "
            "recording before running it"
        )
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="lctk_session")
    sub = parser.add_subparsers(dest="command", required=True)

    check = sub.add_parser("check", help="validate a session without launching it")
    check.add_argument("session")
    check.add_argument(
        "--stamps",
        action="store_true",
        help="for a live session, listen to every sensor topic and check its stamps",
    )
    check.add_argument(
        "--seconds", type=float, default=5.0, help="how long --stamps listens"
    )

    listing = sub.add_parser("list", help="list sessions in the given directories")
    listing.add_argument("directories", nargs="*")

    new = sub.add_parser("new", help="scaffold a session from an existing one")
    new.add_argument("target")
    new.add_argument("--from", dest="template", required=True)

    args = parser.parse_args(argv)
    if args.command == "check":
        return _check(args.session, args.stamps, args.seconds)
    if args.command == "list":
        return _list(args.directories)
    return _new(args.target, args.template)


if __name__ == "__main__":
    sys.exit(main())
