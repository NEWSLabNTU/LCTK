"""Compressed camera input and a per-camera processing rate (Constellation #4)."""

from __future__ import annotations

from pathlib import Path

import pytest
from lctk_launch.config_parser import parse_config
from lctk_launch.node_plan import (
    NodeSpec,
    RunSettings,
    build_node_plan,
    constellation_graph,
)

REPO = Path(__file__).resolve().parents[3]
TARGET = REPO / "ros/lctk_launch/config/targets/solid_600_aruco_1_v1.json5"
DETECTOR = REPO / "ros/lctk_launch/config/board/solid_600/velodyne.json5"


def _session(tmp_path, camera: str) -> str:
    path = tmp_path / "session.yaml"
    path.write_text(
        "devices:\n"
        "  lidars:\n    l:\n      pointcloud_topic: /l/points\n"
        f"  cameras:\n    c:\n{camera}"
        "markers:\n  board:\n"
        f"    target_config: {TARGET}\n    detector_config: {DETECTOR}\n"
        "    pairs:\n      - [l, c]\n"
        "sync: { tolerance_ms: 50, queue_size: 100, drop_policy: reject_new }\n"
    )
    return str(path)


COMPRESSED = (
    "      image_topic: /cam/image_raw/compressed\n"
    "      transport: compressed\n"
    "      max_rate_hz: 10\n"
)


def test_compressed_camera_reaches_the_locator(tmp_path):
    pipeline = parse_config(_session(tmp_path, COMPRESSED))
    plan = build_node_plan(pipeline, RunSettings())
    locator = next(
        e
        for e in plan
        if isinstance(e, NodeSpec) and e.executable == "aruco_locator_node"
    )
    assert locator.parameters["image_transport"] == "compressed"
    assert locator.parameters["max_rate_hz"] == 10.0
    assert ("image", "/cam/image_raw/compressed") in locator.remappings


def test_camera_info_and_solver_use_the_base_topic(tmp_path):
    pipeline = parse_config(_session(tmp_path, COMPRESSED))
    (camera,) = constellation_graph(pipeline)["cameras"]
    assert camera["camera_info"] == "/cam/camera_info"
    (solver,) = pipeline.lidar_camera_solvers
    assert solver.camera_topic == "/cam/image_raw"


@pytest.mark.parametrize(
    ("camera", "message"),
    [
        (
            "      image_topic: /cam/image_raw\n      transport: compressed\n",
            "ending in",
        ),
        (
            "      image_topic: /cam/image_raw\n      transport: theora\n",
            "raw' or 'compressed",
        ),
        ("      image_topic: /cam/image_raw\n      max_rate_hz: -1\n", "max_rate_hz"),
    ],
)
def test_bad_camera_transport_settings_are_refused(tmp_path, camera, message):
    with pytest.raises(ValueError, match=message):
        parse_config(_session(tmp_path, camera))
