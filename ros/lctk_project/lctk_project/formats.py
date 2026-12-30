"""Export formats and the anchor: putting a solution into another stack's files.

`solution.json` holds every sensor's pose in its reference sensor's frame. A stack
wants a vehicle tree, so one top-level `anchor:` names a sensor, its parent frame and
where that link's value already lives. Every format then writes the same placed
poses in its own convention, and reads the stack's current calibration back so
`lctk plan` can show what an export would change before anything is written.

Conventions handled here, once, for every format:

- a pose is the child frame's pose in the parent frame (T_parent_child);
- a solution's camera poses are optical frames (the frame_id the camera publishes);
  Autoware names the REP-103 `camera_link` instead, converted in the Autoware format
  only, with the rotation `lctk_autoware_export` owns;
- frame names are the header frame_ids `lctk.lock` recorded; a format maps them to
  its own names only where they differ.
"""

from __future__ import annotations

import hashlib
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

from .project import ProjectError

FORMATS = ("autoware", "tf", "urdf")
ANCHOR_SOURCES = ("autoware", "urdf", "tf", "value")
DEFAULT_KIT_FRAME = "sensor_kit_base_link"

_ANCHOR_KEYS = {"sensor", "parent", "from", "file", "link", "value"}
_KEYS = {
    "autoware": {"sensor_kit", "kit_frame", "frames"},
    "tf": {"file", "publish"},
    "urdf": {"file"},
}


# --- configuration -------------------------------------------------------------


@dataclass(frozen=True)
class Anchor:
    sensor: str
    source: str
    parent: str | None = None
    file: str | None = None
    link: str | None = None  # the anchor sensor's name in the source, if it differs
    value: tuple[tuple[float, float, float], tuple[float, float, float]] | None = None


@dataclass(frozen=True)
class ExportSpec:
    format: str
    file: str
    frames: dict[str, str] = field(default_factory=dict)  # sensor -> name in the format
    kit_frame: str = DEFAULT_KIT_FRAME
    publish: bool = False


def _mapping(value, where: str) -> dict:
    if not isinstance(value, dict):
        raise ProjectError(f"{where} must be a mapping")
    return value


def _refuse_unknown(section: dict, allowed: set[str], where: str) -> None:
    unknown = sorted(set(section) - allowed)
    if unknown:
        raise ProjectError(
            f"{where}: unknown key(s) {', '.join(unknown)}; "
            f"accepted: {', '.join(sorted(allowed))}"
        )


def parse_anchor(
    raw, sensors: set[str], exports: dict[str, ExportSpec]
) -> Anchor | None:
    if raw is None:
        return None
    raw = _mapping(raw, "anchor")
    _refuse_unknown(raw, _ANCHOR_KEYS, "anchor")
    sensor = raw.get("sensor")
    if sensor not in sensors:
        raise ProjectError(f"anchor.sensor {sensor!r} is not in rig")
    source = raw.get("from")
    if source not in ANCHOR_SOURCES:
        raise ProjectError(
            f"anchor.from must be one of {', '.join(ANCHOR_SOURCES)}, not {source!r}"
        )
    value = None
    if source == "value":
        given = _mapping(raw.get("value"), "anchor.value")
        try:
            xyz = tuple(float(v) for v in given["xyz"])
            rpy = tuple(float(v) for v in given["rpy"])
        except (KeyError, TypeError, ValueError) as error:
            raise ProjectError(
                "anchor.value needs xyz: [x, y, z] (m) and rpy: [r, p, y] (rad)"
            ) from error
        if len(xyz) != 3 or len(rpy) != 3:
            raise ProjectError("anchor.value xyz and rpy take three numbers each")
        value = (xyz, rpy)
        if not raw.get("parent"):
            raise ProjectError("anchor.parent is required with from: value")
    if source == "autoware":
        if "autoware" not in exports:
            raise ProjectError(
                "anchor.from: autoware reads export.autoware.sensor_kit; add that export"
            )
        if raw.get("file"):
            raise ProjectError(
                "anchor.file: from autoware uses export.autoware.sensor_kit; state it once"
            )
    if source == "urdf" and not raw.get("file"):
        raise ProjectError("anchor.from: urdf needs anchor.file, the robot's URDF")
    return Anchor(
        sensor=sensor,
        source=source,
        parent=raw.get("parent"),
        file=raw.get("file"),
        link=raw.get("link"),
        value=value,
    )


def parse_exports(raw, sensors: set[str]) -> dict[str, ExportSpec]:
    if raw is None:
        return {}
    raw = _mapping(raw, "export")
    _refuse_unknown(raw, set(FORMATS), "export")
    specs = {}
    for name, section in raw.items():
        section = _mapping(section, f"export.{name}")
        _refuse_unknown(section, _KEYS[name], f"export.{name}")
        key = "sensor_kit" if name == "autoware" else "file"
        path = section.get(key)
        if not isinstance(path, str) or not path:
            raise ProjectError(f"export.{name}.{key} must be a path")
        frames = _mapping(section.get("frames", {}), f"export.{name}.frames")
        for sensor in frames:
            if sensor not in sensors:
                raise ProjectError(f"export.{name}.frames names '{sensor}', not in rig")
        if name == "autoware" and not frames:
            raise ProjectError(
                "export.autoware.frames: map each sensor to its kit entry, e.g. "
                "{top_lidar: velodyne_top_base_link, cam0: camera0/camera_link}"
            )
        if name == "tf" and Path(path).suffix not in (".yaml", ".yml", ".py"):
            raise ProjectError("export.tf.file must end in .yaml or .launch.py")
        specs[name] = ExportSpec(
            format=name,
            file=path,
            frames=dict(frames),
            kit_frame=str(section.get("kit_frame", DEFAULT_KIT_FRAME)),
            publish=bool(section.get("publish", False)),
        )
    return specs


# --- geometry --------------------------------------------------------------------


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    from lctk_autoware_export.frames import rpy_to_matrix as convert

    return convert(roll, pitch, yaw)


def matrix_to_rpy(rotation: np.ndarray) -> tuple[float, float, float]:
    from lctk_autoware_export.frames import matrix_to_rpy as convert

    return convert(rotation)


def transform(rotation: np.ndarray, translation) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = rotation
    t[:3, 3] = np.asarray(translation, dtype=float).reshape(3)
    return t


def invert(t: np.ndarray) -> np.ndarray:
    r = t[:3, :3]
    return transform(r.T, -r.T @ t[:3, 3])


def quaternion_xyzw(rotation: np.ndarray) -> list[float]:
    from scipy.spatial.transform import Rotation

    return [float(v) for v in Rotation.from_matrix(rotation).as_quat()]


def from_quaternion(translation, xyzw) -> np.ndarray:
    from scipy.spatial.transform import Rotation

    return transform(Rotation.from_quat(xyzw).as_matrix(), translation)


def difference(a: np.ndarray, b: np.ndarray) -> tuple[float, float]:
    """(rotation degrees, translation metres) between two poses of one frame."""
    delta = invert(a) @ b
    cosine = (np.trace(delta[:3, :3]) - 1.0) / 2.0
    angle = math.degrees(math.acos(max(-1.0, min(1.0, cosine))))
    return angle, float(np.linalg.norm(a[:3, 3] - b[:3, 3]))


def optical_in_camera_link() -> np.ndarray:
    from lctk_autoware_export.frames import OPTICAL_IN_CAMERA_LINK

    return np.asarray(OPTICAL_IN_CAMERA_LINK, dtype=float)


# --- placing a solution ---------------------------------------------------------


@dataclass
class Placed:
    """Every sensor's pose in one parent frame, with the facts formats need."""

    parent: str
    poses: dict[str, np.ndarray]  # sensor -> T(parent -> sensor's header frame)
    frames: dict[str, str]  # sensor -> header frame_id
    kinds: dict[str, str]  # sensor -> lidar | camera
    sigma_rotation_deg: dict[str, float]
    sigma_translation_m: dict[str, float]


def place(
    solution: dict,
    anchor: Anchor | None,
    anchor_pose: np.ndarray | None,
    parent: str | None,
) -> Placed:
    """Move a solution's poses from its reference frame into the anchor's parent frame.

    T(parent -> sensor) = T(parent -> anchor) @ inv(T(ref -> anchor)) @ T(ref -> sensor).
    Without an anchor the parent is the reference sensor's own frame.
    """
    poses = {name: np.asarray(p, dtype=float) for name, p in solution["poses"].items()}
    frames = dict(solution["frames"])
    if anchor is None:
        base = np.eye(4)
        parent = frames[solution["reference"]]
    else:
        if anchor.sensor not in poses:
            raise ProjectError(
                f"anchor sensor {anchor.sensor!r} is not in the solution"
            )
        base = anchor_pose @ invert(poses[anchor.sensor])
    return Placed(
        parent=parent,
        poses={name: base @ pose for name, pose in poses.items()},
        frames=frames,
        kinds=dict(solution.get("kinds", {})),
        sigma_rotation_deg=dict(solution.get("sigma_rotation_deg", {})),
        sigma_translation_m=dict(solution.get("sigma_translation_m", {})),
    )


# --- reading anchors -----------------------------------------------------------


def _autoware_doc(path: Path):
    from ruamel.yaml import YAML

    yaml_rt = YAML()
    yaml_rt.preserve_quotes = True
    if not path.is_file():
        raise ProjectError(f"no Autoware sensor kit file at '{path}'")
    return yaml_rt, yaml_rt.load(path.read_text(encoding="utf-8"))


def _entry_to_transform(entry) -> np.ndarray:
    return transform(
        rpy_to_matrix(float(entry["roll"]), float(entry["pitch"]), float(entry["yaw"])),
        [float(entry["x"]), float(entry["y"]), float(entry["z"])],
    )


def _transform_to_entry(t: np.ndarray) -> dict:
    roll, pitch, yaw = matrix_to_rpy(t[:3, :3])
    x, y, z = t[:3, 3]
    return {
        "x": round(float(x), 6),
        "y": round(float(y), 6),
        "z": round(float(z), 6),
        "roll": round(float(roll), 6),
        "pitch": round(float(pitch), 6),
        "yaw": round(float(yaw), 6),
    }


def read_urdf_joints(path: Path) -> dict[str, tuple[str, np.ndarray]]:
    """child link -> (parent link, T(parent -> child)) for every fixed joint's origin."""
    if not path.is_file():
        raise ProjectError(f"no URDF at '{path}'")
    text = path.read_text(encoding="utf-8")
    # A snippet has several top-level joints; wrap it so it parses either way.
    try:
        root = ET.fromstring(text)
    except ET.ParseError:
        root = ET.fromstring(f"<robot>{text}</robot>")
    joints = {}
    for joint in root.iter("joint"):
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is None or child is None:
            continue
        origin = joint.find("origin")
        xyz = [0.0, 0.0, 0.0]
        rpy = [0.0, 0.0, 0.0]
        if origin is not None:
            xyz = [float(v) for v in origin.get("xyz", "0 0 0").split()]
            rpy = [float(v) for v in origin.get("rpy", "0 0 0").split()]
        joints[child.get("link")] = (
            parent.get("link"),
            transform(rpy_to_matrix(*rpy), xyz),
        )
    return joints


def read_tf_yaml(path: Path) -> dict[str, tuple[str, np.ndarray]]:
    """child -> (parent, T(parent -> child)) from a transforms YAML."""
    if not path.is_file():
        raise ProjectError(f"no transforms file at '{path}'")
    raw = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    out = {}
    for entry in raw.get("transforms", []):
        out[entry["child"]] = (
            entry["parent"],
            from_quaternion(entry["translation"], entry["rotation_xyzw"]),
        )
    return out


def read_live_tf(parent: str, child: str, seconds: float = 3.0) -> np.ndarray:
    import rclpy
    from rclpy.duration import Duration
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    rclpy.init()
    node = rclpy.create_node("lctk_anchor")
    try:
        buffer = Buffer()
        TransformListener(buffer, node)
        import time

        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if buffer.can_transform(parent, child, Time(), Duration(seconds=0)):
                msg = buffer.lookup_transform(parent, child, Time()).transform
                t, q = msg.translation, msg.rotation
                return from_quaternion([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])
        raise ProjectError(f"no transform {parent} -> {child} on /tf or /tf_static")
    finally:
        node.destroy_node()
        rclpy.shutdown()


def anchor_pose(
    anchor: Anchor,
    exports: dict[str, ExportSpec],
    frames: dict[str, str],
    kinds: dict[str, str],
    resolve_path,
) -> tuple[str, np.ndarray]:
    """(parent frame, T(parent -> anchor sensor's header frame)) from the anchor's source."""
    frame = frames[anchor.sensor]
    if anchor.source == "value":
        xyz, rpy = anchor.value
        return anchor.parent, transform(rpy_to_matrix(*rpy), xyz)
    if anchor.source == "autoware":
        spec = exports["autoware"]
        child = anchor.link or spec.frames.get(anchor.sensor)
        if child is None:
            raise ProjectError(
                f"export.autoware.frames does not map the anchor sensor '{anchor.sensor}'"
            )
        _, doc = _autoware_doc(resolve_path(spec.file))
        kit = doc.get(spec.kit_frame) if doc else None
        if kit is None or child not in kit:
            raise ProjectError(
                f"{spec.file}: no '{spec.kit_frame}/{child}' entry to anchor on"
            )
        if anchor.parent and anchor.parent != spec.kit_frame:
            raise ProjectError(
                f"anchor.parent '{anchor.parent}' differs from the kit frame "
                f"'{spec.kit_frame}' the Autoware file uses"
            )
        t = _entry_to_transform(kit[child])
        if kinds.get(anchor.sensor) == "camera":
            t = t @ optical_in_camera_link()
        return spec.kit_frame, t
    link = anchor.link or frame
    if anchor.source == "urdf":
        joints = read_urdf_joints(resolve_path(anchor.file))
    elif anchor.file:
        joints = read_tf_yaml(resolve_path(anchor.file))
    else:
        if not anchor.parent:
            raise ProjectError("anchor.parent is required to read the live TF tree")
        return anchor.parent, read_live_tf(anchor.parent, link)
    if link not in joints:
        raise ProjectError(f"{anchor.file}: no joint or transform with child '{link}'")
    parent, t = joints[link]
    if anchor.parent and anchor.parent != parent:
        raise ProjectError(
            f"{anchor.file}: '{link}' hangs from '{parent}', not anchor.parent "
            f"'{anchor.parent}'"
        )
    return parent, t


# --- formats ---------------------------------------------------------------------


@dataclass
class Change:
    sensor: str
    name: str  # the sensor's name in the format
    rotation_deg: float | None  # None: new entry
    translation_m: float | None
    sigma_rotation_deg: float
    sigma_translation_m: float

    def describe(self) -> str:
        if self.rotation_deg is None:
            return f"{self.name}: new"
        text = f"{self.name}: {self.rotation_deg:.3f} deg, {self.translation_m * 1000:.1f} mm"
        sigmas = []
        if self.sigma_rotation_deg > 0:
            sigmas.append(self.rotation_deg / self.sigma_rotation_deg)
        if self.sigma_translation_m > 0:
            sigmas.append(self.translation_m / self.sigma_translation_m)
        if sigmas:
            text += f" ({max(sigmas):.1f} sigma)"
        return text


@dataclass
class Rendered:
    """What an export would write, and how that differs from what is there."""

    spec: ExportSpec
    path: Path
    text: str
    changes: list[Change]

    @property
    def sha256(self) -> str:
        return "sha256:" + hashlib.sha256(self.text.encode()).hexdigest()

    def unchanged(self) -> bool:
        return (
            self.path.is_file() and self.path.read_text(encoding="utf-8") == self.text
        )


def _changes(
    placed: Placed,
    names: dict[str, str],
    current: dict[str, np.ndarray],
    new: dict[str, np.ndarray],
) -> list[Change]:
    out = []
    for sensor, name in sorted(names.items()):
        old = current.get(name)
        rot = trans = None
        if old is not None:
            rot, trans = difference(old, new[name])
        out.append(
            Change(
                sensor=sensor,
                name=name,
                rotation_deg=rot,
                translation_m=trans,
                sigma_rotation_deg=placed.sigma_rotation_deg.get(sensor, 0.0),
                sigma_translation_m=placed.sigma_translation_m.get(sensor, 0.0),
            )
        )
    return out


def _children(placed: Placed, spec: ExportSpec) -> dict[str, str]:
    """sensor -> its name in the format; the parent frame itself is not a child."""
    return {
        sensor: spec.frames.get(sensor, frame)
        for sensor, frame in sorted(placed.frames.items())
        if sensor in placed.poses and frame != placed.parent
    }


def render_autoware(
    placed: Placed, spec: ExportSpec, path: Path, anchor: Anchor | None
) -> Rendered:
    import io

    if placed.parent != spec.kit_frame:
        raise ProjectError(
            f"export.autoware writes under '{spec.kit_frame}', but the solution is placed "
            f"in '{placed.parent}': anchor the rig to the kit frame (anchor.from: autoware)"
        )
    yaml_rt, doc = _autoware_doc(path)
    kit = doc.get(spec.kit_frame) if doc else None
    if kit is None:
        raise ProjectError(f"{path}: no '{spec.kit_frame}' key")
    names = {s: spec.frames[s] for s in spec.frames if s in placed.poses}
    if anchor is not None and anchor.source == "autoware":
        names.pop(anchor.sensor, None)  # the measured reference; never rewritten
    current, new = {}, {}
    for sensor, child in names.items():
        t = placed.poses[sensor]
        if placed.kinds.get(sensor) == "camera":
            t = t @ invert(optical_in_camera_link())
        new[child] = t
        if child in kit:
            current[child] = _entry_to_transform(kit[child])
        entry = _transform_to_entry(t)
        if child in kit:
            for key, value in entry.items():
                kit[child][key] = value
        else:
            kit[child] = entry
    buffer = io.StringIO()
    yaml_rt.dump(doc, buffer)
    return Rendered(
        spec, path, buffer.getvalue(), _changes(placed, names, current, new)
    )


def render_tf(placed: Placed, spec: ExportSpec, path: Path) -> Rendered:
    names = _children(placed, spec)
    new = {name: placed.poses[sensor] for sensor, name in names.items()}
    current = {}
    if path.suffix in (".yaml", ".yml") and path.is_file():
        current = {child: t for child, (_, t) in read_tf_yaml(path).items()}
    entries = []
    for name in names.values():
        t = new[name]
        entries.append((name, [float(v) for v in t[:3, 3]], quaternion_xyzw(t[:3, :3])))
    if path.suffix == ".py":
        lines = [
            '"""Static transforms written by lctk from a Constellation calibration."""',
            "",
            "from launch import LaunchDescription",
            "from launch_ros.actions import Node",
            "",
            "",
            "def generate_launch_description():",
            "    return LaunchDescription([",
        ]
        for name, (x, y, z), (qx, qy, qz, qw) in entries:
            lines.append(
                '        Node(package="tf2_ros", executable="static_transform_publisher", '
                f'arguments=["--x", "{x:.6f}", "--y", "{y:.6f}", "--z", "{z:.6f}", '
                f'"--qx", "{qx:.8f}", "--qy", "{qy:.8f}", "--qz", "{qz:.8f}", '
                f'"--qw", "{qw:.8f}", "--frame-id", "{placed.parent}", '
                f'"--child-frame-id", "{name}"]),'
            )
        lines += ["    ])", ""]
    else:
        lines = [
            "# Written by lctk: pose of each child frame in the parent frame",
            "transforms:",
        ]
        for name, xyz, q in entries:
            lines += [
                f"  - parent: {placed.parent}",
                f"    child: {name}",
                f"    translation: [{', '.join(f'{v:.6f}' for v in xyz)}]",
                f"    rotation_xyzw: [{', '.join(f'{v:.8f}' for v in q)}]",
            ]
        lines.append("")
    return Rendered(spec, path, "\n".join(lines), _changes(placed, names, current, new))


def render_urdf(placed: Placed, spec: ExportSpec, path: Path) -> Rendered:
    names = _children(placed, spec)
    new = {name: placed.poses[sensor] for sensor, name in names.items()}
    current = {}
    if path.is_file():
        current = {child: t for child, (_, t) in read_urdf_joints(path).items()}
    lines = ["<!-- Written by lctk: fixed joints from a Constellation calibration -->"]
    for name in names.values():
        t = new[name]
        roll, pitch, yaw = matrix_to_rpy(t[:3, :3])
        x, y, z = t[:3, 3]
        lines += [
            f'<joint name="{placed.parent}_to_{name}" type="fixed">',
            f'  <parent link="{placed.parent}"/>',
            f'  <child link="{name}"/>',
            f'  <origin xyz="{x:.6f} {y:.6f} {z:.6f}" rpy="{roll:.8f} {pitch:.8f} {yaw:.8f}"/>',
            "</joint>",
        ]
    lines.append("")
    return Rendered(spec, path, "\n".join(lines), _changes(placed, names, current, new))


def render(
    placed: Placed, spec: ExportSpec, path: Path, anchor: Anchor | None
) -> Rendered:
    if spec.format == "autoware":
        return render_autoware(placed, spec, path, anchor)
    if spec.format == "tf":
        return render_tf(placed, spec, path)
    return render_urdf(placed, spec, path)


def write(rendered: Rendered) -> bool:
    """Write an export, keeping the first .bak of a file lctk did not write; return whether it changed."""
    if rendered.unchanged():
        return False
    path = rendered.path
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.is_file():
        backup = path.with_name(path.name + ".bak")
        if not backup.exists():
            backup.write_bytes(path.read_bytes())
    tmp = path.with_name(f".{path.name}.tmp")
    tmp.write_text(rendered.text, encoding="utf-8")
    tmp.replace(path)
    return True
