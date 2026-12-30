"""Preprocessing: run a pipeline once and keep what it published as a bag.

The pipeline's launch file runs as a process group of its own, files in and topics
out, while `ros2 bag record` records every topic it publishes. Preprocessing ends
when the launch exits or its output goes quiet (most drivers keep running after
their input file ends), and the bag then moves into `.lctk/cache/pipelines/<key>/`
in one rename, so a cache entry is either complete or absent.

Both processes run on a ROS domain of their own, so nothing else on the host can
leak into the recording and the pipeline's topics reach nothing else.
"""

from __future__ import annotations

import datetime as dt
import os
import random
import signal
import subprocess
import time
from pathlib import Path

import yaml

from .pipelines import launch_arguments, record_exclude
from .project import ProjectError
from .resolve import PipelineJob

INFO_FILE = "lctk_pipeline.yaml"
LOG_FILE = "pipeline.log"


def _say(message: str) -> None:
    print(message, flush=True)


def private_domain(avoid: int | None) -> int:
    """A ROS domain for one preprocessing run, away from the host's own."""
    choices = [d for d in range(60, 100) if d != avoid]
    return random.SystemRandom().choice(choices)


def _bag_size(directory: Path) -> int:
    if not directory.is_dir():
        return 0
    return sum(p.stat().st_size for p in directory.iterdir() if p.is_file())


def _stop(process: subprocess.Popen, grace_s: float) -> int:
    if process.poll() is not None:
        return process.returncode
    os.killpg(process.pid, signal.SIGINT)
    try:
        return process.wait(timeout=grace_s)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            return process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            return process.wait()


def _message_counts(bag: Path) -> dict[str, tuple[str, int]]:
    metadata = yaml.safe_load((bag / "metadata.yaml").read_text(encoding="utf-8"))
    info = metadata["rosbag2_bagfile_information"]
    return {
        entry["topic_metadata"]["name"]: (
            entry["topic_metadata"]["type"],
            int(entry.get("message_count", 0)),
        )
        for entry in info["topics_with_message_count"]
    }


def check_output(job: PipelineJob, bag: Path) -> list[str]:
    """What the recording lacks against what the descriptor says it publishes."""
    counts = _message_counts(bag)
    problems = []
    for entry in job.descriptor.publishes:
        if not any(t == entry["type"] and n > 0 for t, n in counts.values()):
            problems.append(f"no {entry['type']} messages were recorded")
    return problems


def preprocess(job: PipelineJob, env: dict | None = None, poll_s: float = 0.5) -> Path:
    """Run the pipeline, record its output, and move the bag into the cache."""
    descriptor = job.descriptor
    cache_root = job.cache.parent
    cache_root.mkdir(parents=True, exist_ok=True)
    stamp = dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    work = cache_root / f".partial-{job.key[:16]}-{stamp}-{os.getpid()}"
    work.mkdir()
    bag = work / "bag"
    env = dict(os.environ if env is None else env)
    host_domain = env.get("ROS_DOMAIN_ID")
    domain = private_domain(int(host_domain) if host_domain else None)
    env["ROS_DOMAIN_ID"] = str(domain)
    env["ROS_LOCALHOST_ONLY"] = "1"
    # Node logs stay with this attempt instead of ~/.ros/log.
    env["ROS_LOG_DIR"] = str(work / "ros_log")

    log = (work / LOG_FILE).open("w", encoding="utf-8")
    command = ["ros2", "launch", str(descriptor.launch), *launch_arguments(job.bound)]
    log.write(f"# {' '.join(command)}\n# ROS_DOMAIN_ID={domain}\n")
    log.flush()
    # Record first, so the pipeline's first messages have somewhere to go.
    # No cache: messages go to disk as they arrive, and the bag's size is the
    # progress signal.
    recorder = subprocess.Popen(
        [
            "ros2",
            "bag",
            "record",
            "-a",
            "--exclude",
            record_exclude(descriptor),
            # mcap appends in chunks as messages arrive, so the file grows with
            # the data (the progress signal) and keeps up with raw images.
            "--storage",
            "mcap",
            "--max-cache-size",
            "0",
            "--polling-interval",
            "50",
            "-o",
            str(bag),
        ],
        env=env,
        stdin=subprocess.DEVNULL,
        stdout=log,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    time.sleep(1.0)
    pipeline = subprocess.Popen(
        command,
        env=env,
        stdin=subprocess.DEVNULL,
        stdout=log,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    _say(f"  {job.recording.name}: preprocessing with pipeline {descriptor.name}")
    started = time.monotonic()
    last_size, last_growth, grew = 0, time.monotonic(), False
    reason = ""
    try:
        while True:
            now = time.monotonic()
            size = _bag_size(bag)
            if size > last_size:
                last_size, last_growth, grew = size, now, True
            if pipeline.poll() is not None:
                reason = f"pipeline exited ({pipeline.returncode})"
                time.sleep(1.0)  # let the recorder take what is in flight
                break
            if grew and now - last_growth > descriptor.quiet_s:
                reason = f"output quiet for {descriptor.quiet_s:g} s"
                break
            if not grew and now - started > descriptor.start_timeout_s:
                reason = f"no output within {descriptor.start_timeout_s:g} s"
                break
            if recorder.poll() is not None:
                reason = f"the recorder exited ({recorder.returncode})"
                break
            time.sleep(poll_s)
    except KeyboardInterrupt:
        reason = "interrupted"
    finally:
        _stop(pipeline, grace_s=15)
        _stop(recorder, grace_s=30)
        log.close()
    elapsed = time.monotonic() - started
    _say(f"  {job.recording.name}: {reason} after {elapsed:.0f} s")
    failure = None
    if reason == "interrupted":
        failure = "preprocessing was interrupted"
    elif not (bag / "metadata.yaml").is_file():
        failure = "the recorder wrote no bag"
    else:
        problems = check_output(job, bag)
        if problems:
            failure = "; ".join(problems)
    if failure is not None:
        failed = cache_root / work.name.replace(".partial-", ".failed-", 1)
        work.rename(failed)
        raise ProjectError(
            f"{job.recording.name}: pipeline {descriptor.name}: {failure} "
            f"({reason}); see {failed / LOG_FILE}"
        )

    info = {
        "pipeline": descriptor.name,
        "pipeline_version": descriptor.version,
        "descriptor": str(descriptor.path),
        "args": dict(sorted(job.bound.values.items())),
        "inputs": dict(sorted(job.inputs.items())),
        "time": descriptor.time,
        "stopped": reason,
        "recorded": dt.datetime.now(dt.timezone.utc).isoformat(),
        "topics": {
            name: {"type": kind, "messages": count}
            for name, (kind, count) in sorted(_message_counts(bag).items())
        },
    }
    # The bag's own directory becomes the cache entry; provenance and the log
    # sit beside its files, where rosbag2 ignores them.
    (work / LOG_FILE).rename(bag / LOG_FILE)
    if (work / "ros_log").is_dir():
        (work / "ros_log").rename(bag / "ros_log")
    (bag / INFO_FILE).write_text(yaml.safe_dump(info, sort_keys=False), "utf-8")
    bag.rename(job.cache)
    work.rmdir()
    for name, (kind, count) in sorted(_message_counts(job.cache).items()):
        _say(f"    {name}: {count} x {kind.rsplit('/', 1)[-1]}")
    return job.cache
