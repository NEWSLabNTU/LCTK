"""Board-identity rules and LiDAR profiles in the session schema (Constellation #3)."""

from __future__ import annotations

import json
from pathlib import Path

import pytest
from lctk_launch import board_identity
from lctk_launch.config_parser import parse_config

REPO = Path(__file__).resolve().parents[3]
TARGETS = REPO / "ros" / "lctk_launch" / "config" / "targets"
SOLID = TARGETS / "solid_600_aruco_1_v1.json5"
DETECTOR = (
    REPO / "ros" / "lctk_launch" / "config" / "board" / "solid_600" / "velodyne.json5"
)


def _target_variant(tmp_path, name: str, side_um: int, marker_ids: list[int]) -> Path:
    """A copy of the solid 600 mm target with another size and ids."""
    import json5

    data = json5.loads(SOLID.read_text())
    data["target_id"] = name
    data["plate"]["side"] = f"{side_um // 1000}mm"
    data["fiducial"]["marker_ids"] = marker_ids
    path = tmp_path / f"{name}.json5"
    path.write_text(json.dumps(data))
    return path


def _session(tmp_path, targets: list[Path], lidars=("a", "b"), profile="vlp32c") -> str:
    lidar_lines = "".join(
        f"    {n}:\n      pointcloud_topic: /{n}/points\n      profile: {profile}\n"
        for n in lidars
    )
    marker_lines = "".join(
        f"  board{i}:\n    target_config: {t}\n    detector_config: {DETECTOR}\n"
        f"    pairs:\n      - [{lidars[0]}, {lidars[-1]}]\n"
        for i, t in enumerate(targets)
    )
    path = tmp_path / "session.yaml"
    path.write_text(
        "devices:\n  lidars:\n"
        + lidar_lines
        + "markers:\n"
        + marker_lines
        + "sync: { tolerance_ms: 50, queue_size: 100, drop_policy: reject_new }\n"
    )
    return str(path)


def _first_marker_id() -> int:
    import json5

    return json5.loads(SOLID.read_text())["fiducial"]["marker_ids"][0]


def test_equal_sizes_with_two_lidars_are_refused(tmp_path):
    other = _target_variant(
        tmp_path, "solid_600_other", 600_000, [_first_marker_id() + 10]
    )
    with pytest.raises(ValueError, match="plate sides differ by at least 100 mm"):
        parse_config(_session(tmp_path, [SOLID, other]))


def test_equal_sizes_with_one_lidar_are_allowed(tmp_path):
    other = _target_variant(
        tmp_path, "solid_600_other", 600_000, [_first_marker_id() + 10]
    )
    parse_config(_session(tmp_path, [SOLID, other], lidars=("a",)))


def test_different_sizes_with_two_lidars_parse_and_report_a_range(tmp_path):
    large = _target_variant(tmp_path, "solid_900", 900_000, [_first_marker_id() + 10])
    pipeline = parse_config(_session(tmp_path, [SOLID, large]))
    (pair,) = pipeline.target_pairs
    assert pair.gap_m == pytest.approx(0.15)
    resolution = pipeline.lidars["a"].resolution_deg
    assert board_identity.distinguishable_range_m(
        pair.gap_m, resolution
    ) == pytest.approx(0.15 / __import__("math").tan(__import__("math").radians(1.33)))


def test_shared_aruco_ids_across_targets_are_refused(tmp_path):
    large = _target_variant(tmp_path, "solid_900", 900_000, [_first_marker_id()])
    with pytest.raises(ValueError, match="ArUco id"):
        parse_config(_session(tmp_path, [SOLID, large]))


def test_markers_naming_one_target_file_are_one_board(tmp_path):
    parse_config(_session(tmp_path, [SOLID, SOLID]))


def test_an_unknown_profile_is_refused(tmp_path):
    with pytest.raises(ValueError, match="unknown LiDAR profile"):
        parse_config(_session(tmp_path, [SOLID], profile="vlp99"))
