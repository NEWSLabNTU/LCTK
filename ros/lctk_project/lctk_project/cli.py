"""`lctk`: calibrate the rig a project's lctk.yaml declares, from any directory.

lctk run [recording...]   bring everything up to date
lctk plan                 what run would do, and every gap, without doing it
lctk init [dir]           write a draft lctk.yaml
lctk review [run]         summarise a finished run
lctk pipelines            the pipelines a project can name
lctk version              which LCTK is running, from where
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import sys
from pathlib import Path

import yaml

from . import discovery, exporting
from .local import LOCAL_NAME, LocalSettings, load_local
from .lock import read_lock, write_lock
from .manifest import lctk_launch_share, session_manifest
from .pipelines import ament_prefixes, list_pipelines, load_descriptor
from .project import (
    LOCK_NAME,
    MANIFEST_NAME,
    STATE_DIR,
    Project,
    ProjectError,
    load_project,
)
from .resolve import Resolved, resolve_one, takes_dir
from .runs import (
    calibrate,
    latest_run,
    lctk_version,
    read_run_info,
    run_fingerprint,
    up_to_date,
    verdict_line,
)

GITIGNORE = "runs/\n.lctk/\n"


def _resolve_all(
    project: Project, local: LocalSettings, names: list[str], *, live: bool
) -> list[Resolved]:
    return [resolve_one(project, local, name, live=live) for name in names]


def _update_lock(project: Project, resolved: list[Resolved]) -> bool:
    lock = read_lock(project.lock_path)
    for r in resolved:
        if r.kind in ("bag", "pipeline") and r.fingerprint is None:
            continue  # nothing resolved (or not preprocessed yet); keep what the lock had
        lock["recordings"][r.name] = r.lock_entry()
    return write_lock(project.lock_path, lock)


def _print_resolved(resolved: list[Resolved]) -> None:
    for r in resolved:
        if r.job is not None:
            print(f"  {r.name} (pipeline: {r.job.descriptor.name})")
            if r.needs_preprocess:
                print("    topics are known once it is preprocessed")
        else:
            where = r.location or ("running graph" if r.kind == "live" else "?")
            print(f"  {r.name} ({r.kind}: {where})")
        for sensor, info in sorted(r.sensors.items()):
            frame = f", frame {info.frame_id}" if info.frame_id else ""
            print(
                f"    {sensor:<14} <- {info.topic} ({info.type.rsplit('/', 1)[-1]}{frame})"
            )


def _check_manifests(
    project: Project, local: LocalSettings, resolved: list[Resolved]
) -> list[str]:
    """Validate each recording's generated manifest with the graph's own parser."""
    todo = [
        r
        for r in resolved
        if not (r.gaps or r.needs_preprocess or (r.kind == "live" and not r.sensors))
    ]
    if not todo:
        return []
    from lctk_launch.config_parser import parse_config

    problems = []
    share = lctk_launch_share()
    for r in todo:
        directory = project.state_dir / "cache" / "plan" / r.name
        directory.mkdir(parents=True, exist_ok=True)
        data = (
            {"kind": "bag", "path": str(r.bag)} if r.kind == "bag" else {"kind": "live"}
        )
        try:
            manifest = session_manifest(
                project, r.name, data, r.sensors, directory / "out", local, share
            )
            path = directory / "session.yaml"
            path.write_text(yaml.safe_dump(manifest, sort_keys=False), encoding="utf-8")
            parse_config(str(path))
        except (ProjectError, ValueError) as error:
            problems.append(f"{r.name}: {error}")
    return problems


def _plan(args) -> int:
    project = load_project(args.project)
    local = load_local(project.directory)
    names = args.recordings or list(project.calibrate.recordings)
    resolved = _resolve_all(project, local, names, live=args.live)
    print(f"project {project.name} ({project.directory})")
    print("resolve")
    _print_resolved(resolved)
    if _update_lock(project, resolved):
        print(f"  {LOCK_NAME} updated")
    gaps = [gap for r in resolved for gap in r.gaps]
    gaps += _check_manifests(project, local, resolved)
    _print_preprocess(project, resolved)
    print("calibrate")
    if any(r.needs_preprocess for r in resolved) and not gaps:
        print("  needed (after preprocessing)")
    elif any(r.kind == "live" for r in resolved):
        print("  needed (a live recording always runs)")
    elif gaps:
        print("  blocked by the gaps below")
    else:
        current = up_to_date(project, run_fingerprint(project, resolved))
        if current is not None:
            print(f"  up to date: {current.relative_to(project.directory)}")
        else:
            print("  needed (no run with these inputs)")
    warnings = [w for r in resolved for w in r.warnings]
    if warnings:
        print("warnings")
        for warning in warnings:
            print(f"  - {warning}")
    if args.stamps:
        print("stamps")
        gaps += _check_stamps(project, resolved, args.seconds)
    if project.exports:
        print("export")
        gaps += _plan_exports(project, resolved, gaps)
    if gaps:
        print("gaps")
        for gap in gaps:
            print(f"  - {gap}")
        return 1
    return 0


def _check_stamps(
    project: Project, resolved: list[Resolved], seconds: float
) -> list[str]:
    """Listen to every live sensor topic; flag future stamps, latency and drift."""
    from lctk_launch.session_cli import _report_stamps
    from lctk_launch.stamp_check import from_live

    topics: dict[str, str] = {}
    for r in resolved:
        if r.kind != "live":
            continue
        for sensor, info in r.sensors.items():
            topics[info.topic] = info.type
            if project.sensors[sensor].type == "camera":
                topics[discovery.camera_info_topic(info.topic)] = discovery.CAMERA_INFO
    if not topics:
        print("  nothing to check: --stamps listens to live recordings (with --live)")
        return []
    if _report_stamps(from_live(topics, seconds)):
        return []
    return ["stamps: problems above; fix clock sync before calibrating"]


def _plan_exports(
    project: Project, resolved: list[Resolved], gaps: list[str]
) -> list[str]:
    """What each export would write, against the run it would come from."""
    run = None
    if not gaps and not any(r.kind == "live" for r in resolved):
        run = up_to_date(project, run_fingerprint(project, resolved))
    note = ""
    if run is None:
        last = latest_run(project)
        if last is None or read_run_info(last).get("status") != "final":
            print("  after calibrate (no finished run to compare yet)")
            return []
        run, note = last, f" (from {last.name}; a new run may differ)"
    try:
        for rendered in exporting.render_all(project, run):
            for line in exporting.describe(rendered, project):
                print(
                    line
                    + (
                        note
                        if line.startswith("  ") and not line.startswith("    ")
                        else ""
                    )
                )
    except ProjectError as error:
        return [f"export: {error}"]
    return []


def _export(project: Project, run: Path, anyway: bool = False) -> None:
    if not project.exports:
        return
    level = (
        (json.loads((run / "solution.json").read_text()).get("verdict") or {}).get(
            "level"
        )
        if (run / "solution.json").is_file()
        else None
    )
    if level == "not usable" and not anyway:
        print(
            "not exported: the verdict is 'not usable'. Fix the reasons above and run "
            "again, or pass --export-anyway"
        )
        return
    for rendered, written in exporting.export_all(project, run):
        try:
            where = rendered.path.relative_to(project.directory)
        except ValueError:
            where = rendered.path
        if written:
            print(f"exported {rendered.spec.format} -> {where}")
            for change in rendered.changes:
                print(f"    {change.describe()}")
        else:
            print(f"export {rendered.spec.format} -> {where}: up to date")


def _print_preprocess(project: Project, resolved: list[Resolved]) -> None:
    jobs = [r for r in resolved if r.job is not None]
    if not jobs:
        return
    print("preprocess")
    for r in jobs:
        if r.needs_preprocess:
            print(
                f"  {r.name}: needed (pipeline {r.job.descriptor.name}, "
                f"time {r.job.descriptor.time}, into {r.job.location})"
            )
        else:
            print(f"  {r.name}: up to date ({r.job.location})")


def _preprocess(
    project: Project, local: LocalSettings, resolved: list[Resolved]
) -> list[Resolved]:
    """Preprocess every pipeline recording without a cache entry; return them re-resolved."""
    from .preprocess import preprocess

    done = []
    for r in resolved:
        if not r.needs_preprocess:
            done.append(r)
            continue
        for warning in r.warnings:
            print(f"warning: {warning}")
        env = dict(os.environ)
        if local.ros_domain_id is not None:
            env["ROS_DOMAIN_ID"] = str(local.ros_domain_id)
        preprocess(r.job, env)
        again = resolve_one(project, local, r.name)
        if again.needs_preprocess or again.gaps:
            raise ProjectError(
                f"{r.name}: preprocessed, but the result does not resolve: "
                + "; ".join(again.gaps or ["no bag in the cache"])
            )
        done.append(again)
    return done


def _run(args) -> int:
    project = load_project(args.project)
    local = load_local(project.directory)
    names = args.recordings or list(project.calibrate.recordings)
    resolved = _resolve_all(project, local, names, live=True)
    gaps = [gap for r in resolved for gap in r.gaps]
    if not gaps and any(r.needs_preprocess for r in resolved):
        resolved = _preprocess(project, local, resolved)
        gaps = [gap for r in resolved for gap in r.gaps]
    gaps += _check_manifests(project, local, resolved)
    if gaps:
        print("cannot run:", file=sys.stderr)
        for gap in gaps:
            print(f"  - {gap}", file=sys.stderr)
        return 1
    if _update_lock(project, resolved):
        print(f"{LOCK_NAME} updated")
    fingerprint = run_fingerprint(project, resolved)
    live = any(r.kind == "live" for r in resolved)
    if not live and not args.force:
        current = up_to_date(project, fingerprint)
        if current is not None:
            print(f"up to date: {current.relative_to(project.directory)}")
            print(f"verdict: {verdict_line(current)}")
            _export(project, current, args.export_anyway)
            return 0
    run = calibrate(project, local, resolved, fingerprint)
    # A live recording became a take: lock it like any other bag.
    takes = []
    for r in resolved:
        if (
            r.kind == "live"
            and r.bag is not None
            and (r.bag / "metadata.yaml").is_file()
        ):
            r.name = r.bag.name
            r.kind = "bag"
            r.location = f"{STATE_DIR}/cache/{takes_dir(project).name}/{r.bag.name}"
            r.fingerprint = discovery.bag_fingerprint(r.bag)
            takes.append(r)
    if takes:
        _update_lock(project, takes)
        for r in takes:
            print(f"kept take {r.name}; solve it again with `lctk run {r.name}`")
    print(f"result: {run.relative_to(project.directory)}")
    print(f"verdict: {verdict_line(run)}")
    _export(project, run, args.export_anyway)
    return 0


def _review(args) -> int:
    project = load_project(args.project)
    run = (project.runs_dir / args.run).resolve() if args.run else latest_run(project)
    if run is None or not run.is_dir():
        print("no runs yet: lctk run", file=sys.stderr)
        return 1
    info = read_run_info(run)
    print(f"run {run.relative_to(project.directory)}: {info.get('status', '?')}")
    print(f"  started {info.get('started', '?')}, finished {info.get('finished', '-')}")
    print(f"  lctk {info.get('lctk_version', '?')}")
    for name in info.get("recordings", {}):
        print(f"  recording {name}")
    print(f"verdict: {verdict_line(run)}")
    report = run / "report.md"
    if report.is_file():
        print(f"report: {report}")
    return 0


def _pipelines(args) -> int:
    try:
        directory = load_project(args.project).directory
    except ProjectError:
        directory = Path.cwd()  # outside a project: the shipped ones still list
    found = list_pipelines(directory, ament_prefixes())
    if not found:
        print("no pipelines found (is LCTK sourced?)")
        return 1
    for name, path in found.items():
        try:
            descriptor = load_descriptor(path, name)
        except ProjectError as error:
            print(f"{name}\n    invalid: {error}")
            continue
        args_text = ", ".join(
            f"{a.name}{'' if a.required else '?'}" for a in descriptor.args.values()
        )
        print(f"{name} ({args_text}) time {descriptor.time}")
        if descriptor.description:
            print(f"    {' '.join(descriptor.description.split())}")
        print(f"    {path}")
    return 0


def _version(args) -> int:
    from importlib.util import find_spec

    spec = find_spec("lctk_project")
    print(f"lctk {lctk_version()}")
    print(f"  from {Path(spec.origin).parent if spec and spec.origin else '?'}")
    print(f"  ROS {os.environ.get('ROS_DISTRO', 'not sourced')}")
    try:
        print(f"  lctk_launch share {lctk_launch_share()}")
    except (LookupError, ValueError) as error:
        print(f"  lctk_launch not found: {error}")
    return 0


# --- init --------------------------------------------------------------------

_GENERIC = {
    "sensing",
    "lidar",
    "camera",
    "cameras",
    "points",
    "pointcloud",
    "pointcloud_raw",
    "points_raw",
    "image",
    "image_raw",
    "image_rect",
    "image_rect_color",
    "compressed",
    "rect",
    "color",
    "rgb",
    "raw",
    "sim",
    "velodyne_points",
    "iv_points",
}


def _sensor_name(info: discovery.TopicInfo, taken: set[str]) -> str:
    """A rig name that discovery will match back to this topic."""
    parts = [
        p for p in info.topic.strip("/").split("/") if p and p.lower() not in _GENERIC
    ]
    candidates = [*(parts[:1] or []), (info.frame_id or "").strip("/")]
    for candidate in candidates:
        name = candidate.replace("-", "_")
        if name and name.lower() not in _GENERIC and name not in taken:
            return name
    base = "lidar" if info.type == discovery.POINT_CLOUD else "camera"
    index = 0
    while f"{base}{index}" in taken:
        index += 1
    return f"{base}{index}"


_MODEL_HINTS = (
    (("seyond", "falcon", "iv_points", "innovusion"), "falcon_k"),
    (("robin",), "robin_w"),
    (("ouster", "os1", "os_cloud"), "os1_128"),
    (("vlp16",), "vlp16"),
    (("vls128", "vls"), "vls128"),
)


def _guess_model(info: discovery.TopicInfo) -> str:
    """A lidar model from its topic or frame name; vlp32c when nothing hints."""
    text = f"{info.topic} {info.frame_id or ''}".lower()
    for hints, model in _MODEL_HINTS:
        if any(hint in text for hint in hints):
            return model
    return "vlp32c"


def draft_manifest(
    topics: dict[str, discovery.TopicInfo], target: str, recording: dict, name: str
) -> dict:
    rig: dict = {}
    raw_images = {t.topic for t in topics.values() if t.type == discovery.IMAGE}
    for info in sorted(topics.values(), key=lambda t: t.topic):
        if info.type == discovery.POINT_CLOUD:
            kind = "lidar"
        elif info.type == discovery.IMAGE or (
            info.type == discovery.COMPRESSED_IMAGE
            and info.topic.removesuffix("/compressed") not in raw_images
        ):
            kind = "camera"
        else:
            continue
        sensor_name = _sensor_name(info, set(rig))
        entry: dict = {"type": kind}
        if kind == "lidar":
            entry["model"] = _guess_model(info)
        if (
            sensor_name.lower() not in info.topic.lower()
            and sensor_name.lower() not in (info.frame_id or "").lower()
        ):
            entry["topic"] = info.topic
        rig[sensor_name] = entry
    return {
        "name": name,
        "rig": rig,
        "targets": [target],
        "recordings": recording,
    }


def examples_dir() -> Path:
    from ament_index_python.packages import (
        PackageNotFoundError,
        get_package_share_directory,
    )

    try:
        return Path(get_package_share_directory("lctk_examples")) / "examples"
    except PackageNotFoundError as error:
        raise ProjectError("lctk_examples is not installed") from error


def _examples(args) -> int:
    for example in sorted(p for p in examples_dir().iterdir() if p.is_dir()):
        readme = example / "README.md"
        summary = ""
        if readme.is_file():
            paragraphs = readme.read_text(encoding="utf-8").split("\n\n")
            summary = " ".join(paragraphs[1].split()) if len(paragraphs) > 1 else ""
        print(f"{example.name:<20} {summary[:100]}")
    return 0


def _init_example(name: str, directory: Path, local_path: Path) -> int:
    import shutil

    source = examples_dir() / name
    if not source.is_dir():
        known = ", ".join(
            sorted(p.name for p in examples_dir().iterdir() if p.is_dir())
        )
        raise ProjectError(f"no example '{name}' (examples: {known})")
    if not (source / MANIFEST_NAME).is_file():
        print(f"'{name}' has no {MANIFEST_NAME} to copy: read {source / 'README.md'}")
        return 1
    for item in source.iterdir():
        if item.name in ("runs", STATE_DIR, LOCK_NAME):
            continue  # host-made; never part of an example
        target = directory / item.name
        if item.is_dir():
            shutil.copytree(item, target, dirs_exist_ok=True)
        else:
            shutil.copy2(item, target)
    local_path.parent.mkdir(exist_ok=True)
    gitignore = directory / ".gitignore"
    if not gitignore.exists():
        gitignore.write_text(GITIGNORE, encoding="utf-8")
    print(f"copied example {name} to {directory}")
    print(f"read {directory / 'README.md'}, then: lctk plan")
    return 0


def _init(args) -> int:
    directory = Path(args.dir).expanduser().resolve()
    manifest = directory / MANIFEST_NAME
    if manifest.exists() and not args.force:
        print(f"{manifest} exists; --force replaces it", file=sys.stderr)
        return 1
    directory.mkdir(parents=True, exist_ok=True)
    local_path = directory / STATE_DIR / LOCAL_NAME
    local_path.parent.mkdir(exist_ok=True)
    local: dict = {}
    if args.example:
        return _init_example(args.example, directory, local_path)
    if args.from_bag:
        bag = Path(args.from_bag).expanduser().resolve()
        topics = discovery.discover_bag(bag)
        local["data_root"] = str(bag.parent)
        recording = {bag.name: {"bag": f"data://{bag.name}"}}
    elif args.from_live:
        topics = discovery.discover_live()
        recording = {"live": {"live": "auto"}}
    else:
        topics = {}
        recording = {"walk1": {"bag": "data://walk1"}}
    draft = draft_manifest(topics, args.target, recording, directory.name)
    if not draft["rig"]:
        draft["rig"] = {
            "lidar": {"type": "lidar", "model": "vlp32c"},
            "camera": {"type": "camera"},
        }
    header = (
        "# lctk project: the rig, its targets and its recordings. Edit freely;\n"
        "# `lctk plan` shows what lctk makes of it. Lidar models: vlp32c, vlp16,\n"
        "# vls128, os1_128, falcon_k, robin_w. Targets: "
        + ", ".join(
            sorted(
                p.stem
                for p in (lctk_launch_share() / "config" / "targets").glob("*.json5")
            )
        )
        + "\n"
    )
    manifest.write_text(
        header + yaml.safe_dump(draft, sort_keys=False), encoding="utf-8"
    )
    if local and not local_path.exists():
        local_path.write_text(yaml.safe_dump(local), encoding="utf-8")
    gitignore = directory / ".gitignore"
    if not gitignore.exists():
        gitignore.write_text(GITIGNORE, encoding="utf-8")
    print(f"wrote {manifest}")
    if local:
        print(f"wrote {local_path} (host settings; not committed)")
    print("next: lctk plan")
    return 0


def _terminate(signum, frame):
    raise KeyboardInterrupt


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="lctk", description=__doc__.splitlines()[0])
    parser.add_argument(
        "--project",
        type=Path,
        default=None,
        help="project directory (default: nearest lctk.yaml)",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p = sub.add_parser("run", help="bring everything up to date")
    p.add_argument("recordings", nargs="*", help="default: calibrate.recordings")
    p.add_argument("--force", action="store_true", help="run even if up to date")
    p.add_argument(
        "--export-anyway",
        action="store_true",
        help="write the exports even when the verdict is 'not usable'",
    )
    p.set_defaults(func=_run)

    p = sub.add_parser("plan", help="what run would do, and every gap")
    p.add_argument("recordings", nargs="*")
    p.add_argument(
        "--live",
        action="store_true",
        help="also inspect the running graph for live recordings",
    )
    p.add_argument(
        "--stamps",
        action="store_true",
        help="with --live: listen to every sensor topic and check its stamps",
    )
    p.add_argument(
        "--seconds", type=float, default=5.0, help="how long --stamps listens"
    )
    p.set_defaults(func=_plan)

    p = sub.add_parser("init", help="write a draft lctk.yaml")
    p.add_argument("dir", nargs="?", default=".")
    source = p.add_mutually_exclusive_group()
    source.add_argument("--from-bag", metavar="BAG")
    source.add_argument("--from-live", action="store_true")
    source.add_argument(
        "--example", metavar="NAME", help="copy an example (lctk examples)"
    )
    p.add_argument("--target", default="solid_600_aruco_1_v1")
    p.add_argument("--force", action="store_true")
    p.set_defaults(func=_init)

    p = sub.add_parser("examples", help="list the example projects")
    p.set_defaults(func=_examples)

    p = sub.add_parser("review", help="summarise a finished run")
    p.add_argument("run", nargs="?", help="a directory under runs/ (default: latest)")
    p.set_defaults(func=_review)

    p = sub.add_parser("pipelines", help="the pipelines a project can name")
    p.set_defaults(func=_pipelines)

    p = sub.add_parser("version", help="which LCTK is running")
    p.set_defaults(func=_version)

    args = parser.parse_args(argv)
    # Ctrl+C and SIGTERM both mean "finish": stop the graph so its final solve runs.
    # SIGINT is restored explicitly because a shell starting lctk in the background
    # hands it down ignored, which would leave lctk deaf to the request.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, _terminate)
    try:
        return args.func(args)
    except ProjectError as error:
        print(f"lctk: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
