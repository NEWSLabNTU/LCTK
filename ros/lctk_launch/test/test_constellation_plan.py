"""`solver_mode=constellation`: one joint solver replaces every pairwise solver (#14)."""

from __future__ import annotations

import json
from pathlib import Path

import pytest
from lctk_launch.config_parser import parse_config
from lctk_launch.node_plan import (
    CONSTELLATION_SHUTDOWN_S,
    Message,
    NodeSpec,
    RunSettings,
    build_node_plan,
    constellation_graph,
    resolve_solver_mode,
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


def _solver(plan) -> NodeSpec:
    return next(
        e
        for e in plan
        if isinstance(e, NodeSpec) and e.executable == "constellation_solver"
    )


def test_the_solver_gets_a_shutdown_budget_for_its_final_solve():
    """Launch's 5 s SIGINT-to-SIGTERM default killed every final solve (#155)."""
    plan = build_node_plan(
        parse_config(str(MULTI)), RunSettings(solver_mode="constellation")
    )
    assert _solver(plan).sigterm_timeout == CONSTELLATION_SHUTDOWN_S
    assert CONSTELLATION_SHUTDOWN_S >= 120
    others = [e for e in plan if isinstance(e, NodeSpec) and e is not _solver(plan)]
    assert all(e.sigterm_timeout is None for e in others)


def test_the_graph_carries_the_idle_time_and_the_session_provenance(tmp_path):
    path = _with_section(tmp_path, "constellation:\n  final_after_idle_s: 4.0\n")
    graph = constellation_graph(parse_config(path))
    assert graph["final_after_idle_s"] == 4.0
    assert graph["session"]["manifest"] == str(Path(path).resolve())
    assert graph["session"]["data"]


def test_a_non_positive_idle_time_is_refused(tmp_path):
    with pytest.raises(ValueError, match="final_after_idle_s"):
        parse_config(
            _with_section(tmp_path, "constellation:\n  final_after_idle_s: 0\n")
        )


def test_a_session_can_state_its_solver_mode(tmp_path):
    """#159: the command line wins, then the session, then the fallback."""
    path = _with_section(tmp_path, "solver_mode: constellation\n")
    stated = parse_config(path).solver_mode
    assert stated == "constellation"
    assert resolve_solver_mode("", stated, "assisted") == "constellation"
    assert resolve_solver_mode("manual", stated, "assisted") == "manual"
    assert resolve_solver_mode("", None, "assisted") == "assisted"


def test_an_unknown_session_solver_mode_is_refused(tmp_path):
    with pytest.raises(ValueError, match="joint"):
        parse_config(_with_section(tmp_path, "solver_mode: joint\n"))


def test_an_ignored_constellation_section_is_warned_about(tmp_path):
    path = _with_section(tmp_path, "constellation:\n  solve_period_s: 5.0\n")
    plan = build_node_plan(parse_config(path), RunSettings(solver_mode="continuous"))
    warnings = [e.text for e in plan if isinstance(e, Message) and "WARNING" in e.text]
    assert warnings and "constellation" in warnings[0]
    plan = build_node_plan(parse_config(str(MULTI)), RunSettings())
    assert not any(isinstance(e, Message) and "WARNING" in e.text for e in plan)


def test_the_shipped_constellation_sessions_state_their_mode():
    for name in ("constellation-solid600-handheld", "multi-host-example"):
        text = (SESSIONS / name / "session.yaml").read_text()
        assert "\nsolver_mode: constellation\n" in text, name


def test_the_tree_goes_to_tf_static_unless_moved(tmp_path):
    """#166: lctk moves the solved tree off /tf_static on a live stack."""
    plan = build_node_plan(
        parse_config(str(MULTI)), RunSettings(solver_mode="constellation")
    )
    assert _solver(plan).remappings == ()
    path = _with_section(tmp_path, "constellation:\n  tf_topic: /lctk/tf_static\n")
    plan = build_node_plan(parse_config(path), RunSettings(solver_mode="constellation"))
    assert _solver(plan).remappings == (("/tf_static", "/lctk/tf_static"),)


def test_a_relative_tf_topic_is_refused(tmp_path):
    with pytest.raises(ValueError, match="tf_topic"):
        parse_config(_with_section(tmp_path, "constellation:\n  tf_topic: tf\n"))
