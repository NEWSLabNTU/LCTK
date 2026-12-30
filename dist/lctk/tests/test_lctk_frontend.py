"""The pip front end: distro selection, payload checks, install and passthrough.

Every payload here is a fake built in tmp_path -- a prefix with payload.json and
an executable `lib/lctk_project/lctk` that records how it was run -- so these
tests need neither ROS nor a network.
"""

from __future__ import annotations

import hashlib
import io
import json
import os
import platform
import subprocess
import sys
import tarfile
from pathlib import Path

import pytest

SRC = Path(__file__).resolve().parents[1] / "src"
sys.path.insert(0, str(SRC))

from lctk import (
    __version__,
    cli,
    fetch,
    payload,
)
from lctk.fetch import FetchError
from lctk.payload import PayloadError

ARCH = payload.machine()

# The fake payload's `lctk`: records argv and the variables the front end sets.
FAKE_ENTRY = """#!/usr/bin/env python3
import json, os, sys
keys = ["AMENT_PREFIX_PATH", "LD_LIBRARY_PATH", "PYTHONPATH", "PATH", "LCTK_PAYLOAD"]
with open(os.environ["FAKE_RECORD"], "w") as f:
    json.dump({"argv": sys.argv[1:], "env": {k: os.environ.get(k) for k in keys}}, f)
"""


def make_prefix(root: Path, version=__version__, distro="humble", arch=ARCH) -> Path:
    (root / "lib" / "lctk_project").mkdir(parents=True)
    (root / "lib" / "python3.10" / "site-packages").mkdir(parents=True)
    (root / "share" / "ament_index").mkdir(parents=True)
    entry = root / "lib" / "lctk_project" / "lctk"
    entry.write_text(FAKE_ENTRY)
    entry.chmod(0o755)
    meta = {
        "format": 1,
        "name": "lctk",
        "version": version,
        "distro": distro,
        "arch": arch,
        "commit": "abc",
        "built": "now",
        "entrypoint": "lib/lctk_project/lctk",
    }
    (root / "payload.json").write_text(json.dumps(meta))
    return root


def make_archive(tmp: Path, name="lctk-test.tar.xz", **meta) -> Path:
    prefix = make_prefix(tmp / "prefix-src", **meta)
    archive = tmp / name
    with tarfile.open(archive, "w:xz") as tar:
        tar.add(prefix, arcname=".")
    return archive


def entry_for(archive: Path) -> dict:
    data = archive.read_bytes()
    return {
        "url": archive.as_uri(),
        "size": len(data),
        "sha256": hashlib.sha256(data).hexdigest(),
    }


def env_for(tmp: Path, **extra) -> dict:
    env = {"LCTK_HOME": str(tmp / "home"), "HOME": str(tmp)}
    env.update(extra)
    return env


# --- distro selection ---------------------------------------------------------


def fake_opt_ros(tmp: Path, *distros: str) -> Path:
    root = tmp / "opt_ros"
    for d in distros:
        (root / d).mkdir(parents=True)
        (root / d / "setup.bash").write_text(f"export ROS_DISTRO={d}\n")
    root.mkdir(exist_ok=True)
    return root


def test_override_wins_over_opt_ros(tmp_path):
    opt = fake_opt_ros(tmp_path, "humble", "jazzy")
    distro, reason = payload.select_distro({"LCTK_ROS_DISTRO": "jazzy"}, opt)
    assert distro == "jazzy"
    assert "LCTK_ROS_DISTRO" in reason


def test_sourced_ros_distro_is_used(tmp_path):
    opt = fake_opt_ros(tmp_path, "humble", "jazzy")
    assert payload.select_distro({"ROS_DISTRO": "humble"}, opt)[0] == "humble"


def test_only_opt_ros_distro_is_used(tmp_path):
    opt = fake_opt_ros(tmp_path, "humble")
    distro, reason = payload.select_distro({}, opt)
    assert distro == "humble"
    assert "only distro" in reason


def test_override_contradicting_sourced_ros_is_refused(tmp_path):
    with pytest.raises(PayloadError, match="source /opt/ros/jazzy/setup.bash"):
        payload.select_distro(
            {"LCTK_ROS_DISTRO": "jazzy", "ROS_DISTRO": "humble"}, fake_opt_ros(tmp_path)
        )


def test_several_unsourced_distros_are_refused(tmp_path):
    opt = fake_opt_ros(tmp_path, "humble", "jazzy")
    with pytest.raises(PayloadError, match="Several ROS distros"):
        payload.select_distro({}, opt)


def test_no_ros_is_refused(tmp_path):
    with pytest.raises(PayloadError, match="No ROS 2 found"):
        payload.select_distro({}, fake_opt_ros(tmp_path))


def test_distro_the_release_does_not_serve_is_refused_naming_the_fix(tmp_path):
    pkg = tmp_path / "pkg"
    pkg.mkdir()
    man = {
        "version": __version__,
        "payloads": {"humble": {ARCH: {"url": "x", "size": 1, "sha256": "0"}}},
    }
    (pkg / "manifest.json").write_text(json.dumps(man))
    p = payload.select(env_for(tmp_path, ROS_DISTRO="jazzy"), pkg_dir=pkg)
    with pytest.raises(PayloadError) as err:
        fetch.ensure(p, {})
    assert "humble" in str(err.value)
    assert "source /opt/ros/humble/setup.bash" in str(err.value)


def test_release_distro_selects_a_download(tmp_path):
    pkg = tmp_path / "pkg"
    pkg.mkdir()
    entry = {"url": "https://example.invalid/a.tar.xz", "size": 1, "sha256": "0"}
    (pkg / "manifest.json").write_text(
        json.dumps({"version": __version__, "payloads": {"humble": {ARCH: entry}}})
    )
    p = payload.select(env_for(tmp_path, ROS_DISTRO="humble"), pkg_dir=pkg)
    assert p.download == entry
    assert p.prefix == tmp_path / "home" / __version__ / f"humble-{ARCH}"
    assert not p.present


# --- install and verification ------------------------------------------------


def target(tmp: Path, distro="humble") -> payload.Payload:
    return payload.Payload(
        distro, ARCH, tmp / "home" / __version__ / f"{distro}-{ARCH}", "test"
    )


def leftovers(p: payload.Payload) -> list:
    return [x.name for x in p.prefix.parent.iterdir() if x.name.startswith(".")]


def test_install_from_archive_is_complete(tmp_path):
    archive = make_archive(tmp_path)
    p = target(tmp_path)
    fetch.install(p, from_file=archive, quiet=True)
    assert p.present
    assert p.entrypoint.is_file()
    assert p.meta["distro"] == "humble"
    assert leftovers(p) == []


@pytest.mark.parametrize(
    "meta, message",
    [
        ({"distro": "jazzy"}, "jazzy"),
        ({"version": "0.0.1"}, "pip install lctk==0.0.1"),
        ({"arch": "riscv64"}, "riscv64"),
    ],
)
def test_archive_for_something_else_is_refused_and_leaves_nothing(
    tmp_path, meta, message
):
    archive = make_archive(tmp_path, **meta)
    p = target(tmp_path)
    with pytest.raises(PayloadError, match=message):
        fetch.install(p, from_file=archive, quiet=True)
    assert not p.prefix.exists()
    assert leftovers(p) == []


def test_archive_without_payload_json_is_refused(tmp_path):
    archive = tmp_path / "bare.tar.xz"
    with tarfile.open(archive, "w:xz") as tar:
        info = tarfile.TarInfo("bin/x")
        tar.addfile(info, io.BytesIO(b""))
    with pytest.raises(PayloadError, match="no payload.json"):
        fetch.install(target(tmp_path), from_file=archive, quiet=True)


def test_archive_escaping_its_root_is_refused(tmp_path):
    archive = tmp_path / "evil.tar.xz"
    with tarfile.open(archive, "w:xz") as tar:
        info = tarfile.TarInfo("../outside")
        tar.addfile(info, io.BytesIO(b""))
    with pytest.raises(FetchError, match="escapes"):
        fetch.install(target(tmp_path), from_file=archive, quiet=True)
    assert not (tmp_path / "home" / __version__ / "outside").exists()


def test_offline_archive_named_in_the_release_must_match_its_hash(tmp_path):
    archive = make_archive(tmp_path)
    entry = dict(entry_for(archive), sha256="0" * 64)
    with pytest.raises(FetchError, match="sha256"):
        fetch.install(
            target(tmp_path), from_file=archive, manifest_entry=entry, quiet=True
        )


def test_download_is_verified_then_installed(tmp_path):
    archive = make_archive(tmp_path)
    p = payload.Payload(
        "humble", ARCH, target(tmp_path).prefix, "test", entry_for(archive)
    )
    fetch.install(p, quiet=True)
    assert p.present
    assert not (p.prefix.parent / ".downloads" / archive.name).exists()


@pytest.mark.parametrize(
    "field, value, message", [("size", 7, "bytes"), ("sha256", "0" * 64, "sha256")]
)
def test_download_with_wrong_size_or_hash_is_refused(tmp_path, field, value, message):
    archive = make_archive(tmp_path)
    entry = dict(entry_for(archive), **{field: value})
    p = payload.Payload("humble", ARCH, target(tmp_path).prefix, "test", entry)
    with pytest.raises(FetchError, match=message):
        fetch.install(p, quiet=True)
    assert not p.prefix.exists()
    assert list((p.prefix.parent / ".downloads").iterdir()) == []


def test_reinstall_replaces_the_payload(tmp_path):
    p = target(tmp_path)
    fetch.install(p, from_file=make_archive(tmp_path / "a"), quiet=True)
    (p.prefix / "stale").write_text("x")
    fetch.install(p, from_file=make_archive(tmp_path / "b"), quiet=True)
    assert not (p.prefix / "stale").exists()
    assert leftovers(p) == []


def test_no_download_refuses_naming_offline_install(tmp_path):
    # LCTK_NO_DOWNLOAD with a release that could download it.
    p = payload.Payload(
        "humble",
        ARCH,
        target(tmp_path).prefix,
        "test",
        {"url": "https://example.invalid/x", "size": 1, "sha256": "0"},
    )
    with pytest.raises(FetchError, match="lctk install --from"):
        fetch.ensure(p, {"LCTK_NO_DOWNLOAD": "1"})


# --- environment ---------------------------------------------------------------


def test_environment_puts_the_payload_first(tmp_path):
    prefix = make_prefix(tmp_path / "p")
    p = payload.Payload("humble", ARCH, prefix, "test")
    env = payload.environment(
        p,
        {
            "AMENT_PREFIX_PATH": "/opt/ros/humble",
            "LD_LIBRARY_PATH": "/opt/ros/humble/lib",
            "PATH": "/usr/bin",
        },
    )
    assert env["AMENT_PREFIX_PATH"].split(os.pathsep) == [
        str(prefix),
        "/opt/ros/humble",
    ]
    assert env["LD_LIBRARY_PATH"].split(os.pathsep) == [
        str(prefix / "lib"),
        "/opt/ros/humble/lib",
    ]
    assert env["PYTHONPATH"] == str(prefix / "lib" / "python3.10" / "site-packages")
    assert env["LCTK_PAYLOAD"] == str(prefix)


def test_unsourced_ros_is_sourced_for_the_child(tmp_path):
    opt = fake_opt_ros(tmp_path, "humble")
    (opt / "humble" / "setup.bash").write_text(
        "export ROS_DISTRO=humble\nexport AMENT_PREFIX_PATH=/opt/ros/humble\n"
    )
    env = cli.ros_environment("humble", {"PATH": os.environ["PATH"]}, opt)
    assert env["ROS_DISTRO"] == "humble"
    assert env["AMENT_PREFIX_PATH"] == "/opt/ros/humble"


def test_sourced_ros_is_left_alone(tmp_path):
    opt = fake_opt_ros(tmp_path, "humble")
    base = {"AMENT_PREFIX_PATH": str(opt / "humble"), "MARK": "kept"}
    assert cli.ros_environment("humble", base, opt) == base


# --- the command, end to end ------------------------------------------------------


def run_lctk(tmp: Path, *args: str, **extra) -> subprocess.CompletedProcess:
    env = {
        "PATH": os.environ["PATH"],
        "HOME": str(tmp),
        "PYTHONPATH": str(SRC),
        "LCTK_HOME": str(tmp / "home"),
        "LCTK_ROS_DISTRO": "humble",
        # Marks ROS as sourced, so the front end does not source a real one.
        "AMENT_PREFIX_PATH": "/opt/ros/humble",
        "FAKE_RECORD": str(tmp / "record.json"),
    }
    env.update(extra)
    return subprocess.run(
        [sys.executable, "-m", "lctk", *args],
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )


def test_unknown_commands_pass_through_to_the_payload(tmp_path):
    archive = make_archive(tmp_path)
    assert run_lctk(tmp_path, "install", "--from", str(archive)).returncode == 0
    done = run_lctk(tmp_path, "run", "--dry", "project dir", "-x")
    assert done.returncode == 0, done.stderr
    record = json.loads((tmp_path / "record.json").read_text())
    prefix = tmp_path / "home" / __version__ / f"humble-{ARCH}"
    assert record["argv"] == ["run", "--dry", "project dir", "-x"]
    assert record["env"]["AMENT_PREFIX_PATH"].split(os.pathsep)[0] == str(prefix)
    assert record["env"]["LD_LIBRARY_PATH"].split(os.pathsep)[0] == str(prefix / "lib")
    assert record["env"]["LCTK_PAYLOAD"] == str(prefix)


def test_exec_runs_any_command_in_the_payload_environment(tmp_path):
    archive = make_archive(tmp_path)
    run_lctk(tmp_path, "install", "--from", str(archive))
    done = run_lctk(tmp_path, "exec", "sh", "-c", 'echo "$LCTK_PAYLOAD"')
    assert done.returncode == 0, done.stderr
    assert done.stdout.strip() == str(
        tmp_path / "home" / __version__ / f"humble-{ARCH}"
    )


def test_missing_payload_without_download_fails_naming_the_fix(tmp_path):
    done = run_lctk(tmp_path, "run", LCTK_NO_DOWNLOAD="1")
    assert done.returncode == 1
    assert "lctk install --from" in done.stderr
    assert not (tmp_path / "record.json").exists()


def test_distro_mismatch_is_refused_by_the_command(tmp_path):
    done = run_lctk(tmp_path, "run", ROS_DISTRO="jazzy")
    assert done.returncode == 1
    assert "source /opt/ros/humble/setup.bash" in done.stderr


def test_version_reports_front_end_payload_and_distro(tmp_path):
    archive = make_archive(tmp_path)
    run_lctk(tmp_path, "install", "--from", str(archive))
    done = run_lctk(tmp_path, "version")
    assert done.returncode == 0, done.stderr
    assert f"lctk front end: {__version__}" in done.stdout
    assert "ros distro: humble (LCTK_ROS_DISTRO=humble)" in done.stdout
    assert f"payload: {__version__} at {tmp_path / 'home'}" in done.stdout


def test_lctk_prefix_runs_a_source_build(tmp_path):
    prefix = make_prefix(tmp_path / "install")
    done = run_lctk(tmp_path, "plan", LCTK_PREFIX=str(prefix), LCTK_NO_DOWNLOAD="1")
    assert done.returncode == 0, done.stderr
    record = json.loads((tmp_path / "record.json").read_text())
    assert record["argv"] == ["plan"]
    assert record["env"]["LCTK_PAYLOAD"] == str(prefix)


def test_machine_names_are_normalised(monkeypatch):
    monkeypatch.setattr(platform, "machine", lambda: "AMD64")
    assert payload.machine() == "x86_64"
    monkeypatch.setattr(platform, "machine", lambda: "arm64")
    assert payload.machine() == "aarch64"


def test_help_works_without_a_payload_or_ros(tmp_path):
    done = run_lctk(tmp_path, "--help", ROS_DISTRO="jazzy")
    assert done.returncode == 0, done.stderr
    assert "lctk install" in done.stdout
    assert "No payload can run here yet" in done.stdout
