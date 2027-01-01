"""Runs: one directory per calibration, and the processes that fill it.

`runs/<time>/` holds `run_info.json` (what ran, on what, with which LCTK) and the
result files at its top level; `runs/<time>/recordings/<name>/` holds what each
recording's graph wrote, its generated `session.yaml` and its play_launch log.
`runs/latest` points at the newest run.

A run is reused when nothing it depends on changed: the rig, the targets, the
calibrate section, the lock entries of its recordings, and the LCTK version.
"""

from __future__ import annotations

import datetime as dt
import hashlib
import json
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import yaml

from .local import LocalSettings
from .manifest import session_manifest
from .project import Project, ProjectError
from .resolve import Resolved, takes_dir

RUN_INFO = "run_info.json"
RESULT_FILES = (
    "report.md",
    "solution.json",
    "transforms.yaml",
    "static_transforms.launch.py",
    "sensors.urdf.xacro.snippet",
    "observations.jsonl",
)


def lctk_version() -> str:
    from importlib.metadata import PackageNotFoundError, version

    try:
        return version("lctk_project")
    except PackageNotFoundError:
        return "unknown"


def run_fingerprint(project: Project, resolved: list[Resolved]) -> str:
    material = {
        "rig": project.raw.get("rig"),
        "targets": project.raw.get("targets"),
        "calibrate": project.raw.get("calibrate"),
        "recordings": {r.name: r.lock_entry() for r in resolved},
        "version": lctk_version(),
    }
    blob = json.dumps(material, sort_keys=True, default=str).encode()
    return "sha256:" + hashlib.sha256(blob).hexdigest()


def latest_run(project: Project) -> Path | None:
    link = project.runs_dir / "latest"
    return link.resolve() if link.exists() else None


def read_run_info(run: Path) -> dict:
    path = run / RUN_INFO
    return json.loads(path.read_text(encoding="utf-8")) if path.is_file() else {}


def up_to_date(project: Project, fingerprint: str) -> Path | None:
    """The latest run, if it finished with a final result for exactly these inputs."""
    run = latest_run(project)
    if run is None:
        return None
    info = read_run_info(run)
    if info.get("fingerprint") == fingerprint and info.get("status") == "final":
        return run
    return None


def _stamp() -> str:
    return dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H-%M-%SZ")


def new_run_dir(project: Project) -> Path:
    project.runs_dir.mkdir(exist_ok=True)
    run = project.runs_dir / _stamp()
    suffix = 1
    while run.exists():
        suffix += 1
        run = project.runs_dir / f"{_stamp()}-{suffix}"
    run.mkdir()
    return run


def point_latest(project: Project, run: Path) -> None:
    link = project.runs_dir / "latest"
    tmp = project.runs_dir / ".latest.tmp"
    if tmp.is_symlink() or tmp.exists():
        tmp.unlink()
    tmp.symlink_to(run.name)
    tmp.replace(link)


def write_run_info(run: Path, info: dict) -> None:
    tmp = run / f".{RUN_INFO}.tmp"
    tmp.write_text(json.dumps(info, indent=2, sort_keys=True), encoding="utf-8")
    tmp.replace(run / RUN_INFO)


def _final_solution(out: Path, since: float) -> dict | None:
    path = out / "solution.json"
    if not path.is_file() or path.stat().st_mtime < since:
        return None
    try:
        solution = json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError:
        return None  # being written; atomic rename makes this rare
    run = solution.get("run") or {}
    return solution if run.get("final") else None


def _launch_command(
    session_dir: Path, log_dir: Path, local: LocalSettings
) -> list[str]:
    launcher = shutil.which("play_launch")
    rviz = "true" if local.rviz else "false"
    if launcher:
        return [
            launcher,
            "launch",
            "--log-dir",
            str(log_dir),
            "lctk_launch",
            "session.launch.py",
            f"session:={session_dir}",
            f"enable_rviz:={rviz}",
        ]
    return [
        "ros2",
        "launch",
        "lctk_launch",
        "session.launch.py",
        f"session:={session_dir}",
        f"enable_rviz:={rviz}",
    ]


def _stop(process: subprocess.Popen, grace_s: float = 200.0) -> int:
    """SIGINT the process group, as Ctrl+C would; escalate only after `grace_s`.

    The grace covers Constellation's shutdown solve (its node gets 180 s).
    """
    if process.poll() is not None:
        return process.returncode
    os.killpg(process.pid, signal.SIGINT)
    try:
        return process.wait(timeout=grace_s)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        return process.wait(timeout=30)


def _say(message: str) -> None:
    print(message, flush=True)


def run_recording(
    project: Project,
    local: LocalSettings,
    resolved: Resolved,
    run: Path,
) -> Path:
    """Run the calibration graph over one recording; return its output directory."""
    directory = run / "recordings" / resolved.name
    out = directory / "out"
    log = directory / "log"
    out.mkdir(parents=True)
    data: dict
    take: Path | None = None
    if resolved.kind == "bag":
        data = {"kind": "bag", "path": str(resolved.bag)}
        if project.calibrate.playback_rate != 1.0:
            data["rate"] = project.calibrate.playback_rate
    else:
        data = {"kind": "live"}
    manifest = session_manifest(
        project, resolved.name, data, resolved.sensors, out, local
    )
    (directory / "session.yaml").write_text(
        yaml.safe_dump(manifest, sort_keys=False), encoding="utf-8"
    )

    env = dict(os.environ)
    if local.ros_domain_id is not None:
        env["ROS_DOMAIN_ID"] = str(local.ros_domain_id)
    started = time.time()
    review = f"http://{local.review_bind_host}:{local.review_port}"
    log.mkdir(parents=True, exist_ok=True)
    console = (log / "console.log").open("w", encoding="utf-8")
    # The graph's console (every node's output) goes to a file: the terminal shows
    # progress, and the log is there when something needs reading.
    graph = subprocess.Popen(
        _launch_command(directory, log, local),
        cwd=directory,
        env=env,
        stdin=subprocess.DEVNULL,
        stdout=console,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    recorder = None
    if resolved.kind == "live":
        take = takes_dir(project) / f"{resolved.name}@{run.name}"
        take.parent.mkdir(parents=True, exist_ok=True)
        topics = sorted(
            {info.topic for info in resolved.sensors.values()}
            | {
                _camera_info(info.topic)
                for name, info in resolved.sensors.items()
                if project.sensors[name].type == "camera"
            }
        )
        recorder = subprocess.Popen(
            ["ros2", "bag", "record", "-o", str(take), *topics],
            cwd=directory,
            env=env,
            stdout=subprocess.DEVNULL,
            start_new_session=True,
        )
        _say(f"  {resolved.name}: live; recording a take to {take}")
        _say(
            f"  review page: {review}. Press Ctrl+C to finish; the final solve runs then."
        )
    else:
        _say(f"  {resolved.name}: playing {resolved.bag} (review page: {review})")

    solves = 0
    # A bag ends: once it has played, plus time for startup and the final solve, a
    # run with no final result is stopped instead of waited on forever. Stopping
    # still runs the node's shutdown solve when there is enough to solve.
    deadline = None
    if resolved.kind == "bag" and resolved.bag is not None:
        deadline = (
            started
            + _bag_duration_s(resolved.bag) / project.calibrate.playback_rate
            + BAG_GRACE_S
        )
    try:
        while True:
            if deadline is not None and time.time() > deadline:
                _say(
                    f"  {resolved.name}: no final result {BAG_GRACE_S:.0f} s after the "
                    "recording should have ended; stopping"
                )
                break
            code = graph.poll()
            if code is not None:
                if _final_solution(out, started) is not None:
                    break
                raise ProjectError(
                    f"{resolved.name}: the calibration graph exited ({code}) before a "
                    f"final result; see {log / 'console.log'}"
                )
            if resolved.kind == "bag" and _final_solution(out, started) is not None:
                break
            progress = _progress(out, started)
            if progress and progress[0] != solves:
                solves = progress[0]
                _, observations, final, level = progress
                if final:
                    _say(
                        f"  {resolved.name}: FINAL result ({level}) over {observations} "
                        "observations. Ctrl+C to finish, or keep moving the board to refine it."
                    )
                else:
                    _say(
                        f"  {resolved.name}: provisional solve over {observations} observations"
                    )
            time.sleep(1.0)
    except KeyboardInterrupt:
        if resolved.kind != "live":
            _say("  interrupted: stopping; the final solve runs on shutdown")
        else:
            _say("  stopping: running the final solve (this takes a minute)")
    finally:
        if recorder is not None:
            _stop(recorder, grace_s=30)
        _stop(graph)
        console.close()
    if _final_solution(out, started) is None:
        _solve_offline(project, resolved, out, started, log)
    if _final_solution(out, started) is None:
        raise ProjectError(
            f"{resolved.name}: no final result was written (too few observations? check "
            f"that the detectors found the board); see {log / 'console.log'}"
        )
    if take is not None:
        resolved.bag = take
    return out


def _solve_offline(
    project: Project, resolved: Resolved, out: Path, since: float, log: Path
) -> None:
    """Finish a recording whose graph stopped before its final solve completed.

    The node saves every observation before it solves, so a final solve cut short
    (a shutdown budget exceeded on a loaded machine) loses nothing but time: the
    same solve runs here, with no deadline.
    """
    observed = out / "observations.jsonl"
    if not observed.is_file() or observed.stat().st_mtime < since:
        return
    from lctk_constellation import cli

    _say(f"  {resolved.name}: the graph stopped before its final solve; solving here")
    argv = ["solve", str(observed), "--out", str(out), "--stability"]
    if project.calibrate.reference:
        argv += ["--reference", project.calibrate.reference]
    if project.calibrate.ptp:
        argv += ["--ptp", *project.calibrate.ptp]
    code = cli.main(argv)
    if code:
        raise ProjectError(f"{resolved.name}: the offline final solve failed ({code})")


# Startup, the idle wait and a final solve on a loaded machine fit well inside this.
BAG_GRACE_S = 600.0


def _bag_duration_s(bag: Path) -> float:
    metadata = yaml.safe_load((bag / "metadata.yaml").read_text(encoding="utf-8"))
    info = metadata["rosbag2_bagfile_information"]
    return float(info.get("duration", {}).get("nanoseconds", 0)) / 1e9


def _camera_info(image_topic: str) -> str:
    from .discovery import camera_info_topic

    return camera_info_topic(image_topic)


def _progress(out: Path, since: float) -> tuple[int, int, bool, str] | None:
    """(solve id, observations, final, verdict level) of the newest written result."""
    path = out / "solution.json"
    if not path.is_file() or path.stat().st_mtime < since:
        return None
    try:
        solution = json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError:
        return None
    run = solution.get("run") or {}
    level = (solution.get("verdict") or {}).get("level", "?")
    return (
        path.stat().st_mtime_ns,
        int(run.get("observations", 0)),
        bool(run.get("final")),
        level,
    )


def combine(project: Project, outputs: list[Path], run: Path) -> None:
    """Put the run's result at its top level: copied for one recording, solved for several."""
    if len(outputs) == 1:
        for name in RESULT_FILES:
            source = outputs[0] / name
            if source.is_file():
                shutil.copy2(source, run / name)
        return
    from lctk_constellation import cli

    argv = [
        "solve",
        *(str(o / "observations.jsonl") for o in outputs),
        "--out",
        str(run),
    ]
    if project.calibrate.reference:
        argv += ["--reference", project.calibrate.reference]
    if project.calibrate.ptp:
        argv += ["--ptp", *project.calibrate.ptp]
    argv.append("--stability")
    _say(f"  solving {len(outputs)} recordings together")
    code = cli.main(argv)
    if code:
        raise ProjectError(f"the combined solve failed ({code})")


def verdict_line(run: Path) -> str:
    path = run / "solution.json"
    if not path.is_file():
        return "no solution"
    solution = json.loads(path.read_text(encoding="utf-8"))
    verdict = solution.get("verdict") or {}
    reasons = verdict.get("reasons") or []
    line = str(verdict.get("level", "unknown"))
    if reasons:
        line += "\n" + "\n".join(f"    - {r}" for r in reasons)
    return line


def calibrate(
    project: Project, local: LocalSettings, resolved: list[Resolved], fingerprint: str
) -> Path:
    run = new_run_dir(project)
    info = {
        "lctk_version": lctk_version(),
        "argv": sys.argv,
        "cwd": str(Path.cwd()),
        "project": str(project.directory),
        "fingerprint": fingerprint,
        "recordings": {r.name: r.lock_entry() for r in resolved},
        "started": dt.datetime.now(dt.timezone.utc).isoformat(),
        "status": "running",
    }
    write_run_info(run, info)
    point_latest(project, run)
    _say(f"run {run.relative_to(project.directory)}")
    try:
        outputs = [run_recording(project, local, r, run) for r in resolved]
        combine(project, outputs, run)
        info["status"] = "final"
    except BaseException:
        info["status"] = "failed"
        raise
    finally:
        info["recordings"] = {r.name: r.lock_entry() for r in resolved}
        info["finished"] = dt.datetime.now(dt.timezone.utc).isoformat()
        write_run_info(run, info)
    return run
