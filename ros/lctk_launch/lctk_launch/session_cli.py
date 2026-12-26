"""`ros2 run lctk_launch lctk_session` -- list, check and scaffold sessions.

Everything here is available without `just`; the justfile only adds name lookup
and this repo's usual defaults.
"""

from __future__ import annotations

import argparse
import shutil
import sys
from pathlib import Path

import yaml

from lctk_launch.session import (
    MANIFEST_NAME,
    SessionError,
    bag_topics,
    parse_data,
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

        from lctk_launch.config_parser import parse_config

        pipeline = parse_config(str(session.manifest))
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
        for child in sorted(root.iterdir()):
            if not (child / MANIFEST_NAME).is_file():
                continue
            resolved = (child / MANIFEST_NAME).resolve()
            if resolved in seen:
                continue
            seen.add(resolved)
            print(f"{child.name:40s} {child}")
    return 0


def _new(target: str, template: str) -> int:
    destination = Path(target).expanduser()
    if destination.exists():
        print(f"{destination} already exists", file=sys.stderr)
        return 1
    try:
        source = resolve_session(template)
    except SessionError as error:
        print(str(error), file=sys.stderr)
        return 1
    shutil.copytree(source.directory, destination, ignore=shutil.ignore_patterns("out"))
    (destination / "out").mkdir(exist_ok=True)
    print(f"created {destination} from {source.directory}")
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
