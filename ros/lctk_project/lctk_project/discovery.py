"""Which topic carries which sensor: discovered from a bag or a live graph.

A sensor's topic is matched by message type and, where several topics share a type,
by the sensor's name appearing in the topic or in the `frame_id` of its messages.
What discovery cannot decide is reported as a gap; the user then states the topic
once (`topic:` on the sensor, or `topics:` on one recording). What it decided is
written to `lctk.lock`, where it is reviewed like any other change.

The matching rules import no ROS. Reading a bag or a graph does, lazily.
"""

from __future__ import annotations

import hashlib
from dataclasses import dataclass
from pathlib import Path

import yaml

from .project import ProjectError, Sensor

POINT_CLOUD = "sensor_msgs/msg/PointCloud2"
IMAGE = "sensor_msgs/msg/Image"
COMPRESSED_IMAGE = "sensor_msgs/msg/CompressedImage"
CAMERA_INFO = "sensor_msgs/msg/CameraInfo"

SENSOR_MESSAGE_TYPES = {"lidar": (POINT_CLOUD,), "camera": (IMAGE, COMPRESSED_IMAGE)}


@dataclass(frozen=True)
class TopicInfo:
    topic: str
    type: str
    frame_id: str | None = None


def camera_info_topic(image_topic: str) -> str:
    """Where a camera's CameraInfo is, by the image_pipeline convention."""
    base = image_topic.removesuffix("/compressed")
    return f"{base.rsplit('/', 1)[0]}/camera_info" if "/" in base else "camera_info"


def _mentions(info: TopicInfo, name: str) -> bool:
    name = name.lower()
    return name in info.topic.lower() or name in (info.frame_id or "").lower()


def match_sensors(
    sensors: list[Sensor], topics: dict[str, TopicInfo], stated: dict[str, str]
) -> tuple[dict[str, TopicInfo], list[str]]:
    """Assign each sensor a topic; return the assignments and what could not be decided.

    `stated` holds the topics the user wrote down, which win outright.
    """
    assigned: dict[str, TopicInfo] = {}
    gaps: list[str] = []
    taken: set[str] = set()
    for sensor in sensors:
        topic = stated.get(sensor.name) or sensor.topic
        if topic is None:
            continue
        if topic not in topics:
            gaps.append(f"{sensor.name}: stated topic {topic} is not in the recording")
            continue
        info = topics[topic]
        if info.type not in SENSOR_MESSAGE_TYPES[sensor.type]:
            gaps.append(
                f"{sensor.name}: stated topic {topic} is {info.type}, not a "
                f"{sensor.type} message"
            )
            continue
        assigned[sensor.name] = info
        taken.add(topic)

    for kind in ("lidar", "camera"):
        pending = [s for s in sensors if s.type == kind and s.name not in assigned]
        if not pending:
            continue
        candidates = [
            info
            for info in topics.values()
            if info.type in SENSOR_MESSAGE_TYPES[kind] and info.topic not in taken
        ]
        if kind == "camera":
            # A raw image and its compressed stream are one camera: prefer raw.
            raw = {c.topic for c in candidates if c.type == IMAGE}
            candidates = [
                c
                for c in candidates
                if not (
                    c.type == COMPRESSED_IMAGE
                    and c.topic.removesuffix("/compressed") in raw
                )
            ]
        for sensor in list(pending):
            named = [c for c in candidates if _mentions(c, sensor.name)]
            if len(named) == 1:
                assigned[sensor.name] = named[0]
                candidates.remove(named[0])
                pending.remove(sensor)
        if len(pending) == 1 and len(candidates) == 1:
            assigned[pending[0].name] = candidates[0]
            pending = []
        for sensor in pending:
            listed = ", ".join(sorted(c.topic for c in candidates)) or "none left"
            gaps.append(
                f"{sensor.name}: cannot tell which {kind} topic is this sensor "
                f"(candidates: {listed}); state it as `topic:` on the sensor"
            )

    for sensor in sensors:
        info = assigned.get(sensor.name)
        if (
            sensor.type == "camera"
            and info is not None
            and camera_info_topic(info.topic) not in topics
        ):
            gaps.append(
                f"{sensor.name}: no CameraInfo at {camera_info_topic(info.topic)}; "
                "the camera needs its intrinsics in the recording"
            )
    return assigned, gaps


# --- bags --------------------------------------------------------------------


def bag_fingerprint(bag: Path) -> str:
    """A cheap identity for a bag: its metadata.yaml lists every file, count and span."""
    metadata = bag / "metadata.yaml"
    if not metadata.is_file():
        raise ProjectError(f"'{bag}' is not a rosbag2 directory (no metadata.yaml)")
    return "sha256:" + hashlib.sha256(metadata.read_bytes()).hexdigest()


def bag_topics(bag: Path) -> dict[str, TopicInfo]:
    """Every topic in a bag with its type, from metadata.yaml (no message read)."""
    metadata = bag / "metadata.yaml"
    if not metadata.is_file():
        raise ProjectError(f"'{bag}' is not a rosbag2 directory (no metadata.yaml)")
    info = yaml.safe_load(metadata.read_text(encoding="utf-8"))
    entries = info["rosbag2_bagfile_information"]["topics_with_message_count"]
    topics = {}
    for entry in entries:
        meta = entry["topic_metadata"]
        if entry.get("message_count", 0) > 0:
            topics[meta["name"]] = TopicInfo(topic=meta["name"], type=meta["type"])
    return topics


def bag_frame_ids(bag: Path, topics: list[str]) -> dict[str, str]:
    """The header frame_id of the first message on each topic."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    metadata = yaml.safe_load((bag / "metadata.yaml").read_text(encoding="utf-8"))
    storage = metadata["rosbag2_bagfile_information"]["storage_identifier"]
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id=storage),
        rosbag2_py.ConverterOptions("", ""),
    )
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    found: dict[str, str] = {}
    while reader.has_next() and len(found) < len(topics):
        topic, data, _ = reader.read_next()
        if topic in found:
            continue
        message = deserialize_message(data, get_message(types[topic]))
        found[topic] = message.header.frame_id
    return found


def discover_bag(bag: Path) -> dict[str, TopicInfo]:
    topics = bag_topics(bag)
    sensor_types = {t for types in SENSOR_MESSAGE_TYPES.values() for t in types}
    wanted = [name for name, info in topics.items() if info.type in sensor_types]
    frames = bag_frame_ids(bag, wanted) if wanted else {}
    return {
        name: TopicInfo(topic=name, type=info.type, frame_id=frames.get(name))
        for name, info in topics.items()
    }


# --- live graphs ---------------------------------------------------------------


def discover_live(seconds: float = 3.0) -> dict[str, TopicInfo]:
    """Every topic in the running graph with its type, and a frame_id where one arrives."""
    import time

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message

    rclpy.init()
    node = rclpy.create_node("lctk_discovery")
    try:
        time.sleep(1.0)  # let discovery settle
        graph = {name: types[0] for name, types in node.get_topic_names_and_types()}
        sensor_types = {t for types in SENSOR_MESSAGE_TYPES.values() for t in types}
        frames: dict[str, str] = {}
        subscriptions = []
        for name, type_name in graph.items():
            if type_name not in sensor_types:
                continue

            def keep(message, topic=name):
                frames.setdefault(topic, message.header.frame_id)

            subscriptions.append(
                node.create_subscription(
                    get_message(type_name), name, keep, qos_profile_sensor_data
                )
            )
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline and len(frames) < len(subscriptions):
            rclpy.spin_once(node, timeout_sec=0.1)
        return {
            name: TopicInfo(topic=name, type=type_name, frame_id=frames.get(name))
            for name, type_name in graph.items()
        }
    finally:
        node.destroy_node()
        rclpy.shutdown()
