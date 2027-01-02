"""Pipelines: ROS launch files that turn raw files into sensor topics.

A pipeline is a launch file plus a descriptor next to it, `<name>.yaml`, stating what
the launch file takes, what it publishes, how good its time source is and which ROS
packages it needs. LCTK's core never reads a raw format: it starts the launch file,
records what it publishes, and treats the recording as any other bag.

Descriptors are found in the project's `pipelines/` and, through the ament index, in
the `share/<pkg>/pipelines/` directory of any installed package. This module reads
them, binds a recording's arguments, hashes input files and computes cache keys. It
imports no ROS, so every rule is testable without a graph.

Design: docs/design/specs/2026-12-30-lctk-projects-design.md
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
from dataclasses import dataclass, field
from pathlib import Path

import yaml

from .project import ProjectError

PIPELINES_DIR = "pipelines"
DESCRIPTOR_VERSION = 1

ARG_KINDS = ("file", "dir", "value", "number")
TIME_QUALITIES = ("absolute", "container", "guessed")
SENSOR_TYPES = ("lidar", "camera", "camera_info")

_DESCRIPTOR_KEYS = {
    "description",
    "launch",
    "args",
    "publishes",
    "time",
    "time_note",
    "depends",
    "quiet_s",
    "start_timeout_s",
    "exclude",
}
_ARG_KEYS = {"required", "kind", "choices", "default", "description"}
_PUBLISH_KEYS = {"type", "sensor_type"}
_DEPEND_KEYS = {"package", "install"}

DEFAULT_QUIET_S = 5.0
DEFAULT_START_TIMEOUT_S = 60.0

# What `time:` means, for `lctk plan` and the guide.
TIME_MEANING = {
    "absolute": "header stamps come from the sensor's own clock",
    "container": (
        "header stamps come from the file's recorded start time plus each frame's "
        "offset; the start time is only as good as the device clock that wrote it"
    ),
    "guessed": (
        "header stamps are assigned when the file is played; timing within the file "
        "is kept, but its alignment to anything played separately is a guess"
    ),
}


@dataclass(frozen=True)
class ArgSpec:
    name: str
    required: bool = False
    kind: str = "value"  # file | dir | value | number (finite, > 0)
    choices: tuple[str, ...] = ()
    default: str | None = None
    description: str | None = None


@dataclass(frozen=True)
class Dependency:
    package: str
    install: str | None = (
        None  # how to get it, when not `apt install ros-<distro>-<pkg>`
    )


@dataclass(frozen=True)
class Descriptor:
    name: str  # as a recording names it: <pkg>/<name>, or <name> for the project's own
    path: Path  # the descriptor file
    launch: Path
    args: dict[str, ArgSpec]
    publishes: tuple[dict, ...]
    time: str
    depends: tuple[Dependency, ...]
    description: str | None = None
    time_note: str | None = None
    quiet_s: float = DEFAULT_QUIET_S
    start_timeout_s: float = DEFAULT_START_TIMEOUT_S
    exclude: tuple[str, ...] = ()  # topic regexes not to record

    @property
    def version(self) -> str:
        """The content of what the pipeline *is*: the descriptor, its launch file, and
        any file beside them that the launch file names (a launch file it includes)."""
        launch_text = self.launch.read_text(encoding="utf-8", errors="replace")
        siblings = sorted(
            p
            for p in self.path.parent.iterdir()
            if p.is_file()
            and p not in (self.path, self.launch)
            and p.name in launch_text
        )
        digest = hashlib.sha256()
        for path in (self.path, self.launch, *siblings):
            digest.update(path.name.encode())
            digest.update(b"\0")
            digest.update(path.read_bytes())
            digest.update(b"\0")
        return "sha256:" + digest.hexdigest()


def _refuse_unknown(section: dict, allowed: set[str], where: str) -> None:
    unknown = sorted(set(section) - allowed)
    if unknown:
        raise ProjectError(
            f"{where}: unknown key(s) {', '.join(unknown)}; "
            f"accepted: {', '.join(sorted(allowed))}"
        )


def _positive(value, where: str) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError) as error:
        raise ProjectError(f"{where} must be a number, not {value!r}") from error
    if not number > 0:
        raise ProjectError(f"{where} must be > 0, not {value!r}")
    return number


def _parse_arg(name: str, raw, where: str) -> ArgSpec:
    where = f"{where}.args.{name}"
    if raw is None:
        raw = {}
    if not isinstance(raw, dict):
        raise ProjectError(f"{where} must be a mapping")
    _refuse_unknown(raw, _ARG_KEYS, where)
    kind = raw.get("kind", "value")
    if kind not in ARG_KINDS:
        raise ProjectError(f"{where}.kind must be one of {', '.join(ARG_KINDS)}")
    choices = raw.get("choices") or ()
    if not isinstance(choices, (list, tuple)):
        raise ProjectError(f"{where}.choices must be a list")
    if choices and kind != "value":
        raise ProjectError(f"{where}: choices apply to value arguments only")
    required = bool(raw.get("required", False))
    default = raw.get("default")
    if required and default is not None:
        raise ProjectError(f"{where}: a required argument takes no default")
    if default is not None:
        default = str(default)
        if choices and default not in [str(c) for c in choices]:
            raise ProjectError(f"{where}.default {default!r} is not one of its choices")
        if kind == "number" and _positive_number(default) is None:
            raise ProjectError(
                f"{where}.default {default!r} is not a number above zero"
            )
    return ArgSpec(
        name=name,
        required=required,
        kind=kind,
        choices=tuple(str(c) for c in choices),
        default=default,
        description=raw.get("description"),
    )


def _positive_number(text: str) -> float | None:
    """`text` as a finite number above zero, else None."""
    try:
        value = float(text)
    except ValueError:
        return None
    return value if math.isfinite(value) and value > 0 else None


def _parse_depend(raw, where: str) -> Dependency:
    if isinstance(raw, str) and raw:
        return Dependency(package=raw)
    if isinstance(raw, dict):
        _refuse_unknown(raw, _DEPEND_KEYS, where)
        package = raw.get("package")
        if isinstance(package, str) and package:
            return Dependency(package=package, install=raw.get("install"))
    raise ProjectError(f"{where} must be a package name or {{package, install}}")


def parse_descriptor(raw, path: Path, name: str) -> Descriptor:
    where = str(path)
    if not isinstance(raw, dict):
        raise ProjectError(f"{where} must be a mapping")
    _refuse_unknown(raw, _DESCRIPTOR_KEYS, where)
    launch = raw.get("launch")
    if not isinstance(launch, str) or not launch:
        raise ProjectError(f"{where}: `launch` names the launch file next to it")
    launch_path = Path(launch)
    if launch_path.is_absolute() or ".." in launch_path.parts:
        raise ProjectError(f"{where}: `launch` must be a file next to the descriptor")
    launch_path = path.parent / launch_path
    if not launch_path.is_file():
        raise ProjectError(f"{where}: launch file '{launch_path}' does not exist")
    args_raw = raw.get("args") or {}
    if not isinstance(args_raw, dict):
        raise ProjectError(f"{where}.args must be a mapping")
    args = {
        str(arg): _parse_arg(str(arg), value, where) for arg, value in args_raw.items()
    }
    publishes_raw = raw.get("publishes")
    if not isinstance(publishes_raw, list) or not publishes_raw:
        raise ProjectError(f"{where}: `publishes` lists at least one message type")
    publishes = []
    for index, entry in enumerate(publishes_raw):
        at = f"{where}.publishes[{index}]"
        if not isinstance(entry, dict):
            raise ProjectError(f"{at} must be a mapping")
        _refuse_unknown(entry, _PUBLISH_KEYS, at)
        if not isinstance(entry.get("type"), str) or "/msg/" not in entry["type"]:
            raise ProjectError(f"{at}.type must be a message type, pkg/msg/Name")
        if entry.get("sensor_type") not in SENSOR_TYPES:
            raise ProjectError(
                f"{at}.sensor_type must be one of {', '.join(SENSOR_TYPES)}"
            )
        publishes.append(dict(entry))
    time = raw.get("time")
    if time not in TIME_QUALITIES:
        raise ProjectError(f"{where}.time must be one of {', '.join(TIME_QUALITIES)}")
    depends_raw = raw.get("depends") or []
    if not isinstance(depends_raw, list):
        raise ProjectError(f"{where}.depends must be a list")
    depends = tuple(
        _parse_depend(d, f"{where}.depends[{i}]") for i, d in enumerate(depends_raw)
    )
    exclude = raw.get("exclude") or []
    if isinstance(exclude, str):
        exclude = [exclude]
    if not isinstance(exclude, list) or not all(isinstance(e, str) for e in exclude):
        raise ProjectError(f"{where}.exclude must be a list of topic regexes")
    for pattern in exclude:
        try:
            re.compile(pattern)
        except re.error as error:
            raise ProjectError(f"{where}.exclude: {pattern!r}: {error}") from error
    return Descriptor(
        name=name,
        path=path,
        launch=launch_path,
        args=args,
        publishes=tuple(publishes),
        time=time,
        depends=depends,
        description=raw.get("description"),
        time_note=raw.get("time_note"),
        quiet_s=_positive(raw.get("quiet_s", DEFAULT_QUIET_S), f"{where}.quiet_s"),
        start_timeout_s=_positive(
            raw.get("start_timeout_s", DEFAULT_START_TIMEOUT_S),
            f"{where}.start_timeout_s",
        ),
        exclude=tuple(exclude),
    )


def load_descriptor(path: Path, name: str) -> Descriptor:
    try:
        raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    except yaml.YAMLError as error:
        raise ProjectError(f"{path}: not valid YAML: {error}") from error
    return parse_descriptor(raw, path, name)


# --- discovery -----------------------------------------------------------------


def ament_prefixes() -> list[Path]:
    return [
        Path(p) for p in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep) if p
    ]


def package_installed(package: str, prefixes: list[Path]) -> bool:
    """Whether the ament index of any prefix registers `package`."""
    return any(
        (prefix / "share/ament_index/resource_index/packages" / package).is_file()
        for prefix in prefixes
    )


def _indexed_packages(prefixes: list[Path]) -> list[tuple[str, Path]]:
    """(package, share dir) for every package the ament index registers, first prefix wins."""
    seen: dict[str, Path] = {}
    for prefix in prefixes:
        index = prefix / "share/ament_index/resource_index/packages"
        if not index.is_dir():
            continue
        for marker in sorted(index.iterdir()):
            seen.setdefault(marker.name, prefix / "share" / marker.name)
    return sorted(seen.items())


def list_pipelines(project_dir: Path, prefixes: list[Path]) -> dict[str, Path]:
    """Every pipeline descriptor visible to a project: name -> descriptor path."""
    found: dict[str, Path] = {}
    local = project_dir / PIPELINES_DIR
    if local.is_dir():
        for path in sorted(local.glob("*.yaml")):
            found[path.stem] = path
    for package, share in _indexed_packages(prefixes):
        directory = share / PIPELINES_DIR
        if directory.is_dir():
            for path in sorted(directory.glob("*.yaml")):
                found.setdefault(f"{package}/{path.stem}", path)
    return found


def find_pipeline(name: str, project_dir: Path, prefixes: list[Path]) -> Descriptor:
    """`<pkg>/<name>` through the ament index; a bare `<name>` from the project's pipelines/."""
    if not isinstance(name, str) or not name or name.count("/") > 1:
        raise ProjectError(
            f"pipeline {name!r}: name it <package>/<pipeline> or, for the project's "
            "own, <pipeline>"
        )
    package, _, stem = name.rpartition("/")
    if not package:
        path = project_dir / PIPELINES_DIR / f"{stem}.yaml"
        if path.is_file():
            return load_descriptor(path, name)
        shipped = sorted(
            n for n in list_pipelines(project_dir, prefixes) if n.endswith(f"/{stem}")
        )
        hint = f"; did you mean {', '.join(shipped)}?" if shipped else ""
        raise ProjectError(f"pipeline '{name}': no {PIPELINES_DIR}/{stem}.yaml{hint}")
    for prefix in prefixes:
        path = prefix / "share" / package / PIPELINES_DIR / f"{stem}.yaml"
        if path.is_file():
            return load_descriptor(path, name)
    if not package_installed(package, prefixes):
        raise ProjectError(
            f"pipeline '{name}': package '{package}' is not installed or not sourced"
        )
    available = sorted(
        n for n in list_pipelines(project_dir, prefixes) if n.startswith(f"{package}/")
    )
    raise ProjectError(
        f"pipeline '{name}': '{package}' has no such pipeline "
        f"(it has: {', '.join(available) or 'none'})"
    )


def apt_package(package: str, distro: str | None = None) -> str:
    distro = distro or os.environ.get("ROS_DISTRO") or "<distro>"
    return f"ros-{distro}-{package.replace('_', '-')}"


def missing_depends(descriptor: Descriptor, prefixes: list[Path]) -> list[str]:
    """One line per package the pipeline needs that is not installed, with how to get it."""
    lines = []
    for dep in descriptor.depends:
        if package_installed(dep.package, prefixes):
            continue
        how = dep.install or f"sudo apt install {apt_package(dep.package)}"
        lines.append(
            f"pipeline {descriptor.name} needs package '{dep.package}', which is not "
            f"installed: {how}"
        )
    return lines


# --- arguments -------------------------------------------------------------------


@dataclass
class BoundArgs:
    """A recording's arguments, checked against its descriptor."""

    values: dict[str, str] = field(default_factory=dict)  # what the launch file gets
    files: dict[str, Path] = field(default_factory=dict)  # file/dir args, resolved
    gaps: list[str] = field(default_factory=list)


def bind_args(descriptor: Descriptor, given: dict, resolve_path) -> BoundArgs:
    """Check `given` against the descriptor and resolve file arguments.

    `resolve_path(text) -> Path` resolves `data://` and project-relative paths. Every
    problem is returned as a gap, so `lctk plan` can list them all at once.
    """
    bound = BoundArgs()
    for name in sorted(set(given) - set(descriptor.args)):
        bound.gaps.append(
            f"pipeline {descriptor.name} takes no argument '{name}' "
            f"(it takes: {', '.join(sorted(descriptor.args)) or 'none'})"
        )
    for name, spec in descriptor.args.items():
        value = given.get(name)
        if value is None:
            if spec.required:
                bound.gaps.append(f"pipeline {descriptor.name} needs argument '{name}'")
                continue
            if spec.default is None:
                continue
            value = spec.default
        if isinstance(value, bool):
            value = "true" if value else "false"
        value = str(value)
        if spec.choices and value not in spec.choices:
            bound.gaps.append(
                f"argument {name}={value!r} is not one of {', '.join(spec.choices)}"
            )
            continue
        if spec.kind == "number" and _positive_number(value) is None:
            bound.gaps.append(f"argument {name}={value!r} is not a number above zero")
            continue
        if spec.kind in ("file", "dir"):
            try:
                path = resolve_path(value)
            except ProjectError as error:
                bound.gaps.append(f"argument {name}: {error}")
                continue
            exists = path.is_file() if spec.kind == "file" else path.is_dir()
            if not exists:
                bound.gaps.append(f"argument {name}: no {spec.kind} at '{path}'")
                continue
            bound.files[name] = path
            value = str(path)
        bound.values[name] = value
    return bound


# --- hashing and the cache key ------------------------------------------------------


class FileHasher:
    """sha256 of input files, remembered by (path, size, mtime) so each is read once."""

    def __init__(self, cache_file: Path):
        self.cache_file = cache_file
        self._entries: dict[str, dict] = {}
        self._dirty = False
        if cache_file.is_file():
            try:
                self._entries = json.loads(cache_file.read_text(encoding="utf-8"))
            except json.JSONDecodeError:
                self._entries = {}  # a damaged cache only costs a rehash

    def _file(self, path: Path) -> str:
        stat = path.stat()
        key = str(path.resolve())
        entry = self._entries.get(key)
        if (
            entry
            and entry.get("size") == stat.st_size
            and entry.get("mtime_ns") == stat.st_mtime_ns
        ):
            return entry["sha256"]
        digest = hashlib.sha256()
        with path.open("rb") as stream:
            for chunk in iter(lambda: stream.read(1 << 20), b""):
                digest.update(chunk)
        value = "sha256:" + digest.hexdigest()
        self._entries[key] = {
            "size": stat.st_size,
            "mtime_ns": stat.st_mtime_ns,
            "sha256": value,
        }
        self._dirty = True
        return value

    def hash(self, path: Path) -> str:
        """A file's sha256; for a directory, the sha256 of its files' names and hashes."""
        if path.is_file():
            return self._file(path)
        digest = hashlib.sha256()
        for item in sorted(p for p in path.rglob("*") if p.is_file()):
            digest.update(item.relative_to(path).as_posix().encode())
            digest.update(b"\0")
            digest.update(self._file(item).encode())
            digest.update(b"\0")
        return "sha256:" + digest.hexdigest()

    def save(self) -> None:
        if not self._dirty:
            return
        self.cache_file.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.cache_file.with_suffix(".tmp")
        tmp.write_text(json.dumps(self._entries, sort_keys=True), encoding="utf-8")
        tmp.replace(self.cache_file)
        self._dirty = False


def cache_key(descriptor: Descriptor, bound: BoundArgs, inputs: dict[str, str]) -> str:
    """What the recorded output depends on: the pipeline, its arguments, its inputs.

    A file argument enters by content, not by path, so moving the data (another
    host, another data root) keeps the cache valid while editing a file does not.
    """
    material = {
        "pipeline": descriptor.name,
        "version": descriptor.version,
        "args": {k: v for k, v in bound.values.items() if k not in bound.files},
        "inputs": inputs,
    }
    blob = json.dumps(material, sort_keys=True).encode()
    return hashlib.sha256(blob).hexdigest()


# Never the pipeline's output: graph bookkeeping and driver diagnostics (which
# would also keep the recording growing after the data ended), and the image_transport
# plugin topics a camera driver advertises beside its raw image (recording them
# would make the plugins encode every frame).
_ALWAYS_EXCLUDED = (
    "/rosout",
    "/rosout_agg",
    "/parameter_events",
    "/diagnostics",
    "/diagnostics_agg",
    "/events/.*",
    ".*/compressedDepth",
    ".*/theora",
    ".*/ffmpeg",
)
COMPRESSED_IMAGE = "sensor_msgs/msg/CompressedImage"


def record_exclude(descriptor: Descriptor) -> str:
    """The `ros2 bag record --exclude` regex for a pipeline's preprocessing."""
    patterns = list(_ALWAYS_EXCLUDED)
    if not any(p["type"] == COMPRESSED_IMAGE for p in descriptor.publishes):
        patterns.append(".*/compressed")
    patterns.extend(descriptor.exclude)
    return "^(" + "|".join(patterns) + ")$"


def launch_arguments(bound: BoundArgs) -> list[str]:
    return [f"{name}:={value}" for name, value in sorted(bound.values.items())]
