"""Every shipped example parses, and the simulator writes a project that does too."""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
from lctk_project import cli, project

EXAMPLES = Path(__file__).resolve().parents[2] / "lctk_examples" / "examples"


def example_names() -> list[str]:
    return sorted(
        p.name for p in EXAMPLES.iterdir() if (p / project.MANIFEST_NAME).is_file()
    )


def test_there_are_examples():
    assert {
        "handheld-solid600",
        "golf-cart",
        "multi-host",
        "sample-velodyne-camera",
    } <= set(example_names())
    for directory in EXAMPLES.iterdir():
        assert (directory / "README.md").is_file(), directory


@pytest.mark.parametrize("name", example_names())
def test_example_parses(name, tmp_path):
    raw = yaml.safe_load((EXAMPLES / name / project.MANIFEST_NAME).read_text())
    parsed = project.parse_project(raw, tmp_path)
    assert parsed.lidars()


def test_init_copies_an_example_without_host_files(tmp_path, monkeypatch):
    fake = tmp_path / "share"
    (fake / "demo" / "runs").mkdir(parents=True)
    (fake / "demo" / project.MANIFEST_NAME).write_text("rig: {}\n")
    (fake / "demo" / "README.md").write_text("# demo\n\nA demo.\n")
    (fake / "demo" / project.LOCK_NAME).write_text("x")
    monkeypatch.setattr(cli, "examples_dir", lambda: fake)
    target = tmp_path / "mine"
    assert cli.main(["init", str(target), "--example", "demo"]) == 0
    assert (target / project.MANIFEST_NAME).is_file()
    assert not (target / "runs").exists() and not (target / project.LOCK_NAME).exists()
    assert (target / ".gitignore").read_text() == cli.GITIGNORE
    assert cli.main(["init", str(tmp_path / "x"), "--example", "nope"]) == 2


def test_rendered_simulation_is_a_project(tmp_path):
    from lctk_constellation.sensor_sim import _write_project

    scene = SimpleNamespace(
        sensors=[
            SimpleNamespace(name="top_lidar", kind="lidar"),
            SimpleNamespace(name="front_lidar", kind="lidar"),
            SimpleNamespace(name="left_camera", kind="camera"),
        ]
    )
    _write_project(
        tmp_path, scene, {"board": "/share/solid_600_aruco_1_v1.json5"}, "top_lidar"
    )
    raw = yaml.safe_load((tmp_path / project.MANIFEST_NAME).read_text())
    parsed = project.parse_project(raw, tmp_path)
    assert parsed.recordings["rendered"].location == "bag"
    assert parsed.sensors["top_lidar"].model == "vlp32c"
    assert parsed.calibrate.reference == "top_lidar"
