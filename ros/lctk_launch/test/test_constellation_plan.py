"""`solver_mode=constellation`: one joint solver replaces every pairwise solver (#14)."""

from __future__ import annotations

import json
from pathlib import Path

import pytest
from lctk_launch.config_parser import parse_config
from lctk_launch.node_plan import (
    NodeSpec,
    RunSettings,
    build_node_plan,
    constellation_graph,
)

SESSIONS = Path(__file__).resolve().parents[3] / "sessions"
MULTI = SESSIONS / "vehicle-multisensor" / "session.yaml"


def _with_section(tmp_path, section: str) -> str:
    path = tmp_path / "session.yaml"
    path.write_text(MULTI.read_text() + "\n" + section)
    return str(path)


def _executables(plan) -> list[str]:
    return [entry.executable for entry in plan if isinstance(entry, NodeSpec)]


def test_constellation_mode_runs_one_joint_solver_and_no_pairwise_solvers():
    plan = build_node_plan(
        parse_config(str(MULTI)), RunSettings(solver_mode="constellation")
    )
    executables = _executables(plan)
    assert executables.count("constellation_solver") == 1
    for pairwise in (
        "lidar_to_camera_solver",
        "lidar_to_lidar_solver",
        "tf_tree_broadcaster",
    ):
        assert pairwise not in executables
    # The observers are unchanged: the joint solver reads their outputs.
    assert "lidar_board_detector" in executables
    assert "aruco_locator_node" in executables


def test_the_graph_covers_every_lidar_and_camera_with_camera_info():
    pipeline = parse_config(str(MULTI))
    graph = constellation_graph(pipeline)
    topics = {d["topic"] for lidar in graph["lidars"] for d in lidar["detections"]}
    detector_namespaces = {
        d.output_topic.rpartition("/")[0] for d in pipeline.lidar_board_detectors
    }
    assert {t.rpartition("/")[0] for t in topics} <= detector_namespaces
    assert all(t.endswith("/board_observation") for t in topics)
    assert {lidar["name"] for lidar in graph["lidars"]} == set(pipeline.lidars)
    assert {c["name"] for c in graph["cameras"]} == set(pipeline.cameras)
    for camera in graph["cameras"]:
        assert camera["camera_info"].endswith("/camera_info")


def test_markers_sharing_a_target_definition_are_one_board():
    """Same file, same ArUco ids: a camera cannot tell them apart, so neither may the solver."""
    graph = constellation_graph(parse_config(str(MULTI)))
    assert len(graph["boards"]) == 1
    board = next(iter(graph["boards"]))
    assert {d["board"] for lidar in graph["lidars"] for d in lidar["detections"]} == {
        board
    }


def test_the_plan_passes_the_graph_as_json():
    plan = build_node_plan(
        parse_config(str(MULTI)), RunSettings(solver_mode="constellation")
    )
    solver = next(
        e
        for e in plan
        if isinstance(e, NodeSpec) and e.executable == "constellation_solver"
    )
    assert json.loads(solver.parameters["graph_json"])["lidars"]


def test_the_constellation_section_reaches_the_graph(tmp_path):
    reference = next(iter(parse_config(str(MULTI)).lidars))
    path = _with_section(
        tmp_path, f"constellation:\n  reference: {reference}\n  solve_period_s: 5.0\n"
    )
    graph = constellation_graph(parse_config(path))
    assert graph["reference"] == reference
    assert graph["solve_period_s"] == 5.0


def test_an_unknown_constellation_key_is_refused(tmp_path):
    with pytest.raises(ValueError, match="solve_periods"):
        parse_config(_with_section(tmp_path, "constellation:\n  solve_periods: 5\n"))


def test_a_reference_that_is_not_a_device_is_refused(tmp_path):
    with pytest.raises(ValueError, match="nowhere"):
        parse_config(_with_section(tmp_path, "constellation:\n  reference: nowhere\n"))


def test_each_lidar_subscribes_once_per_physical_board():
    """vehicle-multisensor runs three markers on one target file; one track per board."""
    graph = constellation_graph(parse_config(str(MULTI)))
    for lidar in graph["lidars"]:
        boards = [d["board"] for d in lidar["detections"]]
        assert len(boards) == len(set(boards)), lidar


def test_constellation_mode_launches_no_overlay():
    plan = build_node_plan(
        parse_config(str(MULTI)),
        RunSettings(solver_mode="constellation", enable_overlay=True),
    )
    assert "pointcloud_image_overlay" not in _executables(plan)
