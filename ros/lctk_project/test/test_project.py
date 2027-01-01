"""lctk.yaml parsing, topic matching, the lock and the generated manifest (no ROS graph)."""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml
from lctk_project import discovery, project
from lctk_project.cli import draft_manifest
from lctk_project.discovery import TopicInfo
from lctk_project.local import load_local, resolve_data_path
from lctk_project.lock import read_lock, recording_entry, sensors_from_entry, write_lock
from lctk_project.manifest import session_manifest

RIG = {
    "rig": {
        "top_lidar": {"type": "lidar", "model": "vlp32c"},
        "front_lidar": {"type": "lidar", "model": "falcon_k"},
        "cam0": {"type": "camera"},
    },
    "targets": ["solid_600_aruco_1_v1"],
    "recordings": {"walk1": {"bag": "data://walk1"}, "live": {"live": "auto"}},
}


def parse(raw: dict, tmp_path: Path) -> project.Project:
    return project.parse_project(raw, tmp_path)


def test_parse_defaults_to_offline_recordings(tmp_path):
    p = parse(RIG, tmp_path)
    assert set(p.sensors) == {"top_lidar", "front_lidar", "cam0"}
    assert p.calibrate.recordings == ("walk1",)
    assert [s.name for s in p.lidars()] == ["top_lidar", "front_lidar"]


@pytest.mark.parametrize(
    ("change", "message"),
    [
        ({"extra": 1}, "unknown key(s) extra"),
        ({"rig": {"x": {"type": "radar"}}}, "type must be one of"),
        ({"rig": {"x": {"type": "lidar", "image": 1}}}, "rig.x: unknown key(s) image"),
        ({"rig": {"cam": {"type": "camera"}}}, "at least one lidar"),
        ({"targets": []}, "list at least one target"),
        ({"recordings": {"a": {"bag": "x", "live": "auto"}}}, "exactly one of"),
        ({"recordings": {"a@b": {"bag": "x"}}}, "'@' is reserved"),
        ({"calibrate": {"recordings": ["nope"]}}, "unknown recording 'nope'"),
        ({"calibrate": {"reference": "nope"}}, "not in rig"),
        ({"calibrate": {"recordings": ["walk1@latest"]}}, "is not live"),
        ({"calibrate": {"solve_period_s": 0}}, "must be > 0"),
    ],
)
def test_parse_refuses(tmp_path, change, message):
    with pytest.raises(
        project.ProjectError, match=message.replace("(", r"\(").replace(")", r"\)")
    ):
        parse({**RIG, **change}, tmp_path)


def test_find_project_walks_up(tmp_path):
    (tmp_path / project.MANIFEST_NAME).write_text(yaml.safe_dump(RIG))
    deep = tmp_path / "a" / "b"
    deep.mkdir(parents=True)
    assert project.find_project(deep) == tmp_path
    with pytest.raises(project.ProjectError, match="lctk init"):
        project.find_project(tmp_path.parent / "elsewhere-that-does-not-exist-lctk")


def test_data_paths(tmp_path, monkeypatch):
    monkeypatch.delenv("LCTK_DATA_ROOT", raising=False)
    local = load_local(tmp_path)
    with pytest.raises(project.ProjectError, match="needs a data root"):
        resolve_data_path("data://walk1", tmp_path, local)
    assert resolve_data_path("bags/x", tmp_path, local) == tmp_path / "bags/x"
    monkeypatch.setenv("LCTK_DATA_ROOT", "/data")
    assert resolve_data_path("data://walk1", tmp_path, load_local(tmp_path)) == Path(
        "/data/walk1"
    )


def test_local_refuses_unknown_keys(tmp_path):
    (tmp_path / ".lctk").mkdir()
    (tmp_path / ".lctk" / "local.yaml").write_text("review_prot: 1\n")
    with pytest.raises(project.ProjectError, match="review_prot"):
        load_local(tmp_path)


TOPICS = {
    "/sim/top_lidar/points": TopicInfo(
        "/sim/top_lidar/points", discovery.POINT_CLOUD, "top_lidar"
    ),
    "/iv_points": TopicInfo("/iv_points", discovery.POINT_CLOUD, "falcon"),
    "/cam0/image_raw": TopicInfo("/cam0/image_raw", discovery.IMAGE, "cam0_optical"),
    "/cam0/image_raw/compressed": TopicInfo(
        "/cam0/image_raw/compressed", discovery.COMPRESSED_IMAGE, "cam0_optical"
    ),
    "/cam0/camera_info": TopicInfo("/cam0/camera_info", discovery.CAMERA_INFO),
}


def test_match_by_name_then_by_elimination(tmp_path):
    p = parse(RIG, tmp_path)
    assigned, gaps = discovery.match_sensors(list(p.sensors.values()), TOPICS, {})
    assert gaps == []
    assert assigned["top_lidar"].topic == "/sim/top_lidar/points"
    assert assigned["front_lidar"].topic == "/iv_points"  # the only lidar topic left
    assert assigned["cam0"].topic == "/cam0/image_raw"  # raw preferred over compressed


def test_match_reports_ambiguity_and_missing_camera_info(tmp_path):
    raw = {
        **RIG,
        "rig": {
            "a": {"type": "lidar"},
            "b": {"type": "lidar"},
            "cam0": {"type": "camera"},
        },
    }
    p = parse(raw, tmp_path)
    topics = {k: v for k, v in TOPICS.items() if k != "/cam0/camera_info"}
    assigned, gaps = discovery.match_sensors(list(p.sensors.values()), topics, {})
    assert "a" not in assigned and "b" not in assigned
    assert any("cannot tell which lidar topic" in g for g in gaps)
    assert any("no CameraInfo" in g for g in gaps)


def test_stated_topics_win_and_are_checked(tmp_path):
    p = parse(RIG, tmp_path)
    sensors = list(p.sensors.values())
    assigned, gaps = discovery.match_sensors(
        sensors, TOPICS, {"cam0": "/cam0/image_raw/compressed"}
    )
    assert assigned["cam0"].type == discovery.COMPRESSED_IMAGE and gaps == []
    _, gaps = discovery.match_sensors(sensors, TOPICS, {"cam0": "/iv_points"})
    assert any("not a camera message" in g for g in gaps)


def test_lock_round_trip_and_quiet_rewrite(tmp_path):
    path = tmp_path / project.LOCK_NAME
    lock = read_lock(path)
    sensors = {"top_lidar": TOPICS["/sim/top_lidar/points"]}
    lock["recordings"]["walk1"] = recording_entry(
        "bag", "data://walk1", "sha256:ab", sensors
    )
    assert write_lock(path, lock) is True
    assert write_lock(path, read_lock(path)) is False  # unchanged: not rewritten
    assert sensors_from_entry(read_lock(path)["recordings"]["walk1"]) == sensors
    path.write_text("version: 99\n")
    with pytest.raises(project.ProjectError, match="lock version"):
        read_lock(path)


def _share(tmp_path: Path) -> Path:
    share = tmp_path / "share"
    (share / "config" / "targets").mkdir(parents=True)
    (share / "config" / "targets" / "solid_600_aruco_1_v1.json5").write_text("{}")
    for preset in ("velodyne", "seyond"):
        board = share / "config" / "board" / "solid_600"
        board.mkdir(parents=True, exist_ok=True)
        (board / f"{preset}.json5").write_text("{}")
    return share


def test_manifest_pairs_presets_and_settings(tmp_path):
    raw = {**RIG, "calibrate": {"reference": "top_lidar", "solve_period_s": 20}}
    p = parse(raw, tmp_path)
    sensors, _ = discovery.match_sensors(list(p.sensors.values()), TOPICS, {})
    out = tmp_path / "out"
    m = session_manifest(
        p,
        "walk1",
        {"kind": "bag", "path": "/b"},
        sensors,
        out,
        load_local(tmp_path),
        _share(tmp_path),
    )
    lidars = m["devices"]["lidars"]
    assert lidars["top_lidar"]["detector_config"].endswith("solid_600/velodyne.json5")
    assert lidars["front_lidar"]["detector_config"].endswith("solid_600/seyond.json5")
    assert lidars["front_lidar"]["profile"] == "falcon_k"
    pairs = m["markers"]["solid_600_aruco_1_v1"]["pairs"]
    assert ["top_lidar", "cam0"] in pairs and ["top_lidar", "front_lidar"] in pairs
    assert m["solver_mode"] == "constellation"
    assert m["constellation"]["output_dir"] == str(out)
    assert m["constellation"]["solve_period_s"] == 20
    assert "transport" not in m["devices"]["cameras"]["cam0"]


def test_manifest_refuses_unresolved_sensors(tmp_path):
    p = parse(RIG, tmp_path)
    with pytest.raises(project.ProjectError, match="no topic resolved for"):
        session_manifest(
            p,
            "walk1",
            {"kind": "live"},
            {},
            tmp_path,
            load_local(tmp_path),
            _share(tmp_path),
        )


def test_draft_names_match_back(tmp_path):
    topics = {
        "/sim/top_lidar/points": TOPICS["/sim/top_lidar/points"],
        "/velodyne_points": TopicInfo(
            "/velodyne_points", discovery.POINT_CLOUD, "velodyne"
        ),
        "/cam0/image_raw/compressed": TOPICS["/cam0/image_raw/compressed"],
        "/cam0/camera_info": TOPICS["/cam0/camera_info"],
    }
    draft = draft_manifest(topics, "solid_600_aruco_1_v1", {"w": {"bag": "x"}}, "p")
    p = parse(draft, tmp_path)
    assigned, gaps = discovery.match_sensors(list(p.sensors.values()), topics, {})
    assert gaps == []
    assert len(assigned) == 3


def test_detector_preset_by_name(tmp_path):
    from lctk_project.manifest import detector_preset

    share = _share(tmp_path)
    target = share / "config" / "targets" / "solid_600_aruco_1_v1.json5"
    named = project.Sensor(name="top", type="lidar", detector="seyond")
    assert detector_preset(target, named, tmp_path, share).name == "seyond.json5"
    missing = project.Sensor(name="top", type="lidar", detector="robin")
    with pytest.raises(project.ProjectError, match="presets: seyond, velodyne"):
        detector_preset(target, missing, tmp_path, share)


def test_playback_rate_reaches_the_bag(tmp_path):
    p = parse({**RIG, "calibrate": {"playback_rate": 0.5}}, tmp_path)
    assert p.calibrate.playback_rate == 0.5
    with pytest.raises(project.ProjectError, match="playback_rate"):
        parse({**RIG, "calibrate": {"playback_rate": 0}}, tmp_path)
    with pytest.raises(project.ProjectError, match="at most 10"):
        parse({**RIG, "calibrate": {"playback_rate": 20}}, tmp_path)
