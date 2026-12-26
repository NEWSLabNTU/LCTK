"""Per-topic stamp sanity (Constellation #6).

Constellation estimates each sensor's clock offset, but only within its prior
(0.3 s), and it assumes every topic's stamps advance with real time. Stamps from a
host without clock sync break both quietly. This check measures, per topic, the
receive time minus ``header.stamp``:

- **future**: stamps ahead of the receiving clock beyond the tolerance, which is
  impossible with synced clocks;
- **latency**: a median delay above ``max_latency_s``, usually an unsynced host or a
  driver stamping late;
- **drift**: latency changing steadily over the sample (a clock running at a
  different rate), above ``max_drift`` seconds per second.

For a bag the receive times are the ones the recorder wrote, so it reports the
clocks as they were when the data was captured.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass
class StampLimits:
    future_tolerance_s: float = 0.005
    max_latency_s: float = 0.5
    max_drift: float = 0.001  # s per s (1 ms per second)
    min_samples: int = 5


@dataclass
class TopicStamps:
    topic: str
    samples: int
    median_latency_s: float
    min_latency_s: float
    drift: float
    problems: list[str] = field(default_factory=list)


def analyze(
    topic: str, received: np.ndarray, stamps: np.ndarray, limits: StampLimits
) -> TopicStamps:
    received = np.asarray(received, dtype=float)
    stamps = np.asarray(stamps, dtype=float)
    if len(received) < limits.min_samples:
        return TopicStamps(
            topic,
            len(received),
            float("nan"),
            float("nan"),
            float("nan"),
            [f"only {len(received)} messages; need {limits.min_samples} to judge"],
        )
    latency = received - stamps
    span = received.max() - received.min()
    drift = (
        float(np.polyfit(received - received.min(), latency, 1)[0])
        if span > 1.0
        else 0.0
    )
    result = TopicStamps(
        topic, len(received), float(np.median(latency)), float(latency.min()), drift
    )
    if result.min_latency_s < -limits.future_tolerance_s:
        result.problems.append(
            f"stamps up to {-result.min_latency_s * 1000:.0f} ms in the future: the "
            "publishing host's clock is ahead of this one"
        )
    if result.median_latency_s > limits.max_latency_s:
        result.problems.append(
            f"median latency {result.median_latency_s * 1000:.0f} ms: an unsynced clock "
            "or a driver stamping late"
        )
    if abs(drift) > limits.max_drift:
        result.problems.append(
            f"latency drifts {drift * 1000:+.1f} ms per second: the clocks run at "
            "different rates"
        )
    return result


def from_bag(path, topics: list[str], max_messages: int = 300) -> dict[str, tuple]:
    """Receive times and header stamps per topic, from the recorder's own timestamps."""
    from rclpy.serialization import deserialize_message
    from rosbag2_py import (
        ConverterOptions,
        SequentialReader,
        StorageFilter,
        StorageOptions,
    )
    from rosidl_runtime_py.utilities import get_message

    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=str(path), storage_id=""), ConverterOptions("cdr", "cdr")
    )
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = [t for t in topics if t in types]
    reader.set_filter(StorageFilter(topics=wanted))
    classes = {t: get_message(types[t]) for t in wanted}
    out = {t: ([], []) for t in wanted}
    while reader.has_next() and any(len(v[0]) < max_messages for v in out.values()):
        topic, data, recv_ns = reader.read_next()
        if len(out[topic][0]) >= max_messages:
            continue
        stamp = deserialize_message(data, classes[topic]).header.stamp
        out[topic][0].append(recv_ns * 1e-9)
        out[topic][1].append(stamp.sec + stamp.nanosec * 1e-9)
    return out


def from_live(topics: dict[str, str], seconds: float) -> dict[str, tuple]:
    """Sample live topics for ``seconds``; ``topics`` maps topic to message type name."""
    import time

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message

    rclpy.init()
    node = rclpy.create_node("lctk_stamp_check")
    out = {t: ([], []) for t in topics}

    def callback(topic):
        def record(msg):
            now = node.get_clock().now().nanoseconds * 1e-9
            out[topic][0].append(now)
            out[topic][1].append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)

        return record

    subs = [
        node.create_subscription(
            get_message(kind), topic, callback(topic), qos_profile_sensor_data
        )
        for topic, kind in topics.items()
    ]
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    del subs
    node.destroy_node()
    rclpy.shutdown()
    return out
