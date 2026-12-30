"""The ``lctk`` command installed by pip.

It answers three commands itself -- ``install``, ``version`` and ``exec`` --
and hands every other one, with its arguments untouched, to the payload's own
``lctk`` (``lib/lctk_project/lctk``), run in the payload's environment. The
payload is downloaded on first use unless ``LCTK_NO_DOWNLOAD`` is set.
"""

from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys
from collections.abc import Mapping
from pathlib import Path

from lctk import __version__
from lctk.fetch import FetchError, ensure, install
from lctk.payload import (
    HOME_VAR,
    OPT_ROS,
    Payload,
    PayloadError,
    environment,
    home,
    manifest,
    ros_is_sourced,
    select,
)

FRONT_END_HELP = f"""\
lctk {__version__} -- LiDAR and Camera Toolkit

Commands answered by this front end:
  lctk install [--from ARCHIVE] [--force]   install the payload for this ROS distro and CPU
  lctk version                              front end, payload and distro in use
  lctk exec CMD [ARG...]                    run any command in the payload's environment
                                            (e.g. `lctk exec ros2 launch ...`)

Every other command is the payload's own `lctk`, run with its arguments as given.
"""


def ros_environment(
    distro: str, base: Mapping[str, str], opt_ros: Path = OPT_ROS
) -> dict[str, str]:
    """``base`` with /opt/ros/<distro> sourced, unless it already is.

    The user normally sources ROS themselves; this covers a fresh shell on a
    host with one distro, where the front end chose it from /opt/ros.
    """
    env = dict(base)
    if ros_is_sourced(env, distro, opt_ros):
        return env
    setup = opt_ros / distro / "setup.bash"
    if not setup.is_file():
        raise PayloadError(
            f"ROS {distro} is not installed: {setup} does not exist.\n"
            f"  Fix: install ROS 2 {distro}, or source the distro you have."
        )
    out = subprocess.run(
        ["bash", "-c", 'source "$1" >/dev/null && env -0', "lctk", str(setup)],
        env=env,
        check=True,
        stdout=subprocess.PIPE,
    ).stdout
    sourced = {}
    for item in out.split(b"\0"):
        if b"=" in item:
            key, _, value = item.partition(b"=")
            sourced[key.decode()] = value.decode(errors="surrogateescape")
    return sourced


def run_env(payload: Payload, base: Mapping[str, str] | None = None) -> dict[str, str]:
    """The full environment of a payload process: ROS sourced, then the payload over it."""
    base = os.environ if base is None else base
    return environment(payload, ros_environment(payload.distro, base))


def _exec(argv: list[str], env: Mapping[str, str]) -> int:
    """Replace this process with ``argv`` (looked up on the new PATH)."""
    exe = argv[0]
    if os.sep not in exe:
        found = shutil.which(exe, path=env.get("PATH"))
        if found is None:
            print(
                f"lctk: {exe}: command not found in the payload's environment",
                file=sys.stderr,
            )
            return 127
        exe = found
    sys.stdout.flush()
    sys.stderr.flush()
    os.execve(exe, argv, dict(env))
    return 0  # not reached


def cmd_install(args: list[str]) -> int:
    parser = argparse.ArgumentParser(
        prog="lctk install",
        description="Install the LCTK payload for this host's ROS distro and CPU.",
    )
    parser.add_argument(
        "--from",
        dest="archive",
        type=Path,
        help="install this payload archive instead of downloading one (works offline)",
    )
    parser.add_argument(
        "--force", action="store_true", help="reinstall even if the payload is present"
    )
    opts = parser.parse_args(args)
    payload = select()
    if payload.present and not opts.force:
        print(
            f"lctk: the {payload.distro} payload is already installed in {payload.prefix}"
        )
        return 0
    install(payload, from_file=opts.archive)
    return 0


def cmd_version(args: list[str]) -> int:
    if args:
        print("lctk version: takes no arguments", file=sys.stderr)
        return 2
    print(f"lctk front end: {__version__} ({Path(__file__).resolve().parent})")
    man = manifest()
    print(f"release manifest: {'yes' if man else 'none (development install)'}")
    print(f"payload home: {home(os.environ)} (${HOME_VAR})")
    try:
        payload = select()
    except PayloadError as e:
        print(f"payload: none\n{e}")
        return 1
    print(f"ros distro: {payload.distro} ({payload.reason})")
    print(f"cpu: {payload.arch}")
    meta = payload.meta
    if not payload.present:
        print(f"payload: not installed yet; `lctk install` puts it in {payload.prefix}")
    elif payload.external:
        version = meta.get("version") if meta else "source build"
        print(f"payload: {version} at {payload.prefix} (LCTK_PREFIX)")
    else:
        print(f"payload: {meta.get('version')} at {payload.prefix}")
        print(f"payload commit: {meta.get('commit')}, built {meta.get('built')}")
    return 0


def cmd_exec(args: list[str]) -> int:
    if not args:
        print("usage: lctk exec CMD [ARG...]", file=sys.stderr)
        return 2
    payload = select()
    ensure(payload)
    return _exec(args, run_env(payload))


def passthrough(args: list[str]) -> int:
    payload = select()
    ensure(payload)
    entry = payload.entrypoint
    if not entry.is_file():
        raise PayloadError(
            f"the payload in {payload.prefix} has no {entry.relative_to(payload.prefix)}.\n"
            "  Fix: reinstall it with `lctk install --force`."
        )
    return _exec([str(entry), *args], run_env(payload))


COMMANDS = {"install": cmd_install, "version": cmd_version, "exec": cmd_exec}


def main(argv: list[str] | None = None) -> int:
    args = sys.argv[1:] if argv is None else argv
    try:
        if not args or args[0] in ("-h", "--help", "help"):
            print(FRONT_END_HELP)
            # The payload's own commands, if it is here; help never downloads,
            # and a host with no usable ROS still gets the front end's help.
            try:
                payload = select()
            except PayloadError as e:
                print(f"No payload can run here yet:\n{e}")
                return 0
            if payload.present and payload.entrypoint.is_file():
                return passthrough(["--help"])
            print(
                "The payload's commands are listed once it is installed (`lctk install`)."
            )
            return 0
        if args[0] == "--version":
            return cmd_version([])
        command = COMMANDS.get(args[0])
        if command is not None:
            return command(args[1:])
        return passthrough(args)
    except (PayloadError, FetchError) as e:
        print(f"lctk: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
