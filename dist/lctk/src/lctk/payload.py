"""Which payload this host runs, where it lives, and the environment to run it in.

LCTK's nodes link one ROS distro's libraries, so each (distro, CPU) pair has
its own PAYLOAD: a relocatable ``colcon build --merge-install`` prefix with
``bin``, ``lib`` and ``share`` (``setup/dist/build-payload.sh``). The wheel
carries none. Its ``manifest.json`` names one archive per (distro, CPU) on the
GitHub release, with its size and sha256; ``lctk install`` (or the first
command that needs it) downloads the one this host needs into

    $LCTK_HOME/<version>/<distro>-<arch>/   (default ~/.local/share/lctk)

Several versions can sit side by side; the front end only ever runs its own.

The distro, in this order:

1. ``LCTK_ROS_DISTRO``, an override for tests and unusual hosts;
2. ``ROS_DISTRO``, set by sourcing a ROS setup file;
3. the only ``/opt/ros/<distro>`` present;
4. otherwise an error naming what was found and the fix.

``LCTK_PREFIX`` points the front end at any LCTK install space instead (a
source build's ``install/``, say): nothing is downloaded and no version is
checked.
"""

from __future__ import annotations

import json
import os
import platform
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path

from lctk import __version__

DISTRO_VAR = "LCTK_ROS_DISTRO"
HOME_VAR = "LCTK_HOME"
PREFIX_VAR = "LCTK_PREFIX"
OPT_ROS = Path("/opt/ros")

# What a payload's payload.json says when it predates the field.
DEFAULT_ENTRYPOINT = "lib/lctk_project/lctk"


class PayloadError(RuntimeError):
    """No payload can serve this environment; the message names the fix."""


def machine() -> str:
    m = platform.machine()
    return {"amd64": "x86_64", "arm64": "aarch64"}.get(m.lower(), m)


def home(env: Mapping[str, str]) -> Path:
    """Where downloaded payloads live."""
    if env.get(HOME_VAR):
        return Path(env[HOME_VAR]).expanduser()
    data = env.get("XDG_DATA_HOME") or str(Path.home() / ".local" / "share")
    return Path(data) / "lctk"


def package_dir() -> Path:
    return Path(__file__).resolve().parent


def manifest(pkg_dir: Path | None = None) -> dict | None:
    """The release manifest shipped in the wheel, or None (a development checkout)."""
    path = (pkg_dir or package_dir()) / "manifest.json"
    if not path.is_file():
        return None
    return json.loads(path.read_text())


def downloads(man: dict | None, arch: str) -> dict[str, dict]:
    """distro -> this CPU's archive entry (url, size, sha256), from the manifest."""
    if not man:
        return {}
    out = {}
    for distro, by_arch in (man.get("payloads") or {}).items():
        if arch in by_arch:
            out[distro] = by_arch[arch]
    return out


def opt_ros_distros(opt_ros: Path = OPT_ROS) -> list[str]:
    """Distros installed under /opt/ros, sorted."""
    if not opt_ros.is_dir():
        return []
    return sorted(d.name for d in opt_ros.iterdir() if (d / "setup.bash").is_file())


def read_meta(prefix: Path) -> dict | None:
    """A payload's own payload.json, or None if it has none."""
    path = prefix / "payload.json"
    if not path.is_file():
        return None
    return json.loads(path.read_text())


@dataclass(frozen=True)
class Payload:
    distro: str
    arch: str
    prefix: Path
    # Why this distro was chosen, for `lctk version` and error messages.
    reason: str
    # The manifest entry to download it from, when this release names one.
    download: dict | None = None
    # True when LCTK_PREFIX chose it: an install space the front end does not manage.
    external: bool = False
    # Distros this release can download for this CPU.
    served: tuple[str, ...] = ()

    @property
    def meta(self) -> dict | None:
        return read_meta(self.prefix)

    @property
    def entrypoint(self) -> Path:
        meta = self.meta or {}
        return self.prefix / meta.get("entrypoint", DEFAULT_ENTRYPOINT)

    @property
    def present(self) -> bool:
        if self.external:
            return self.prefix.is_dir()
        return (self.prefix / "payload.json").is_file()


def install_dir(
    env: Mapping[str, str], distro: str, arch: str, version: str = __version__
) -> Path:
    return home(env) / version / f"{distro}-{arch}"


def select_distro(env: Mapping[str, str], opt_ros: Path = OPT_ROS) -> tuple[str, str]:
    """(distro, reason) for this environment, or PayloadError naming the fix.

    LCTK_ROS_DISTRO overrides, but it may not contradict a ROS that is already
    sourced: the payload would load one distro's libraries into a process set
    up for another.
    """
    override = env.get(DISTRO_VAR, "").strip()
    sourced = env.get("ROS_DISTRO", "").strip()
    if override and sourced and override != sourced:
        raise PayloadError(
            f"{DISTRO_VAR} is '{override}' but this shell has ROS '{sourced}' sourced.\n"
            f"  Fix: open a shell without ROS {sourced} and run"
            f" `source /opt/ros/{override}/setup.bash`, or unset {DISTRO_VAR}."
        )
    if override:
        return override, f"{DISTRO_VAR}={override}"
    if sourced:
        return sourced, f"ROS_DISTRO={sourced}"
    found = opt_ros_distros(opt_ros)
    if len(found) == 1:
        return found[0], f"the only distro under {opt_ros}"
    if not found:
        raise PayloadError(
            f"No ROS 2 found: ROS_DISTRO is unset and {opt_ros} holds no distro.\n"
            "  Fix: install ROS 2 (https://docs.ros.org), then"
            " `source /opt/ros/<distro>/setup.bash`."
        )
    raise PayloadError(
        f"Several ROS distros under {opt_ros} ({', '.join(found)}) and none sourced.\n"
        f"  Fix: `source /opt/ros/{found[0]}/setup.bash` (or the one you use),"
        f" or set {DISTRO_VAR}."
    )


def select(
    env: Mapping[str, str] | None = None,
    pkg_dir: Path | None = None,
    opt_ros: Path = OPT_ROS,
) -> Payload:
    """The payload to run (installed or not yet), or PayloadError saying why there is none."""
    env = os.environ if env is None else env
    arch = machine()
    distro, reason = select_distro(env, opt_ros)

    if env.get(PREFIX_VAR):
        prefix = Path(env[PREFIX_VAR]).expanduser().resolve()
        return Payload(distro, arch, prefix, f"{PREFIX_VAR}={prefix}", external=True)

    remote = downloads(manifest(pkg_dir), arch)
    target = install_dir(env, distro, arch)
    return Payload(
        distro, arch, target, reason, remote.get(distro), served=tuple(sorted(remote))
    )


def unavailable(payload: Payload) -> PayloadError:
    """Why ``payload`` is neither installed nor downloadable, naming the fix."""
    if payload.served:
        first = payload.served[0]
        return PayloadError(
            f"{payload.reason}, but lctk {__version__} has payloads for"
            f" {', '.join(payload.served)} on {payload.arch} only.\n"
            f"  Fix: `source /opt/ros/{first}/setup.bash` in a new shell"
            f" (or set {DISTRO_VAR}), or install the lctk release built for {payload.distro}."
        )
    return PayloadError(
        f"No LCTK payload for {payload.distro}-{payload.arch} is installed in"
        f" {payload.prefix}, and this lctk names no download (a development install?).\n"
        "  Fix: `lctk install --from lctk-<version>-<distro>-<arch>.tar.xz`, or point"
        f" {PREFIX_VAR} at an LCTK install space built from source."
    )


def check_meta(meta: dict | None, distro: str, arch: str, where: str) -> None:
    """Refuse a payload built for another version, distro or CPU."""
    if meta is None:
        raise PayloadError(f"{where} has no payload.json: not an LCTK payload")
    want = (__version__, distro, arch)
    have = (meta.get("version"), meta.get("distro"), meta.get("arch"))
    if have != want:
        raise PayloadError(
            f"{where} is lctk {have[0]} for {have[1]}-{have[2]};"
            f" this front end needs lctk {want[0]} for {want[1]}-{want[2]}.\n"
            f"  Fix: `pip install lctk=={have[0]}` to match it, or install the"
            f" {want[1]}-{want[2]} payload of lctk {want[0]}."
        )


def _prepend(env: dict[str, str], var: str, paths: list[str]) -> None:
    paths = [p for p in paths if p]
    if not paths:
        return
    old = env.get(var, "")
    keep = [p for p in old.split(os.pathsep) if p and p not in paths]
    env[var] = os.pathsep.join(paths + keep)


def python_dirs(prefix: Path) -> list[str]:
    """The payload's Python package directories (colcon's layout differs by Python build)."""
    found = []
    for pattern in ("lib/python3*/site-packages", "local/lib/python3*/dist-packages"):
        found.extend(str(p) for p in sorted(prefix.glob(pattern)) if p.is_dir())
    return found


def environment(
    payload: Payload, base: Mapping[str, str] | None = None
) -> dict[str, str]:
    """The environment every payload process runs in.

    The prefix goes on AMENT_PREFIX_PATH because nodes and `ros2` find
    interfaces, launch files and executables through the ament index, which an
    RPATH cannot replace; lib/ goes on LD_LIBRARY_PATH for the typesupport
    libraries those lookups load, and for libconflux_ffi.so, which conflux_py
    opens with ctypes. ROS's own /opt/ros paths stay behind the payload's.
    """
    env = dict(os.environ if base is None else base)
    prefix = payload.prefix
    _prepend(env, "AMENT_PREFIX_PATH", [str(prefix)])
    _prepend(env, "LD_LIBRARY_PATH", [str(prefix / "lib")])
    _prepend(env, "PYTHONPATH", python_dirs(prefix))
    if (prefix / "bin").is_dir():
        _prepend(env, "PATH", [str(prefix / "bin")])
    env["LCTK_PAYLOAD"] = str(prefix)
    return env


def ros_is_sourced(
    env: Mapping[str, str], distro: str, opt_ros: Path = OPT_ROS
) -> bool:
    """True when this environment already has /opt/ros/<distro> on AMENT_PREFIX_PATH."""
    ros = str(opt_ros / distro)
    return ros in env.get("AMENT_PREFIX_PATH", "").split(os.pathsep)
