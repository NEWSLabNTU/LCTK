"""Pipeline descriptors, discovery, argument binding, cache keys and plan output (no ROS graph)."""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml
from lctk_project import cli, pipelines, project
from lctk_project.local import load_local
from lctk_project.resolve import resolve_one

DESCRIPTOR = {
    "launch": "thing.launch.py",
    "args": {
        "pcap": {"required": True, "kind": "file"},
        "model": {"required": True, "choices": ["VLP16", "VLP32C"]},
        "sensor": {"default": "lidar"},
    },
    "publishes": [{"type": "sensor_msgs/msg/PointCloud2", "sensor_type": "lidar"}],
    "time": "guessed",
    "depends": ["some_driver", {"package": "vendor_driver", "install": "ask vendor"}],
}


def write_pipeline(directory: Path, stem: str = "thing", **changes) -> Path:
    directory.mkdir(parents=True, exist_ok=True)
    raw = {**DESCRIPTOR, **changes}
    (directory / raw["launch"]).write_text("# launch\n")
    path = directory / f"{stem}.yaml"
    path.write_text(yaml.safe_dump(raw))
    return path


def make_prefix(root: Path, packages: dict[str, list[str]]) -> Path:
    """An install prefix whose ament index registers `packages`, with their pipelines."""
    index = root / "share/ament_index/resource_index/packages"
    index.mkdir(parents=True, exist_ok=True)
    for package, stems in packages.items():
        (index / package).write_text("")
        for stem in stems:
            write_pipeline(root / "share" / package / "pipelines", stem)
    return root


def test_descriptor_parses(tmp_path):
    path = write_pipeline(tmp_path)
    d = pipelines.load_descriptor(path, "pkg/thing")
    assert d.launch == tmp_path / "thing.launch.py"
    assert d.args["pcap"].kind == "file" and d.args["pcap"].required
    assert d.args["model"].choices == ("VLP16", "VLP32C")
    assert [dep.package for dep in d.depends] == ["some_driver", "vendor_driver"]
    assert d.version.startswith("sha256:")


@pytest.mark.parametrize(
    ("change", "message"),
    [
        ({"extra": 1}, "unknown key(s) extra"),
        ({"time": "exact"}, "time must be one of"),
        ({"publishes": []}, "lists at least one message type"),
        (
            {"publishes": [{"type": "PointCloud2", "sensor_type": "lidar"}]},
            "pkg/msg/Name",
        ),
        ({"publishes": [{"type": "a/msg/B", "sensor_type": "radar"}]}, "sensor_type"),
        ({"args": {"a": {"kind": "socket"}}}, "kind must be one of"),
        ({"args": {"a": {"required": True, "default": "x"}}}, "takes no default"),
        ({"args": {"a": {"choices": ["x"], "default": "y"}}}, "not one of its choices"),
        ({"args": {"a": {"kind": "file", "choices": ["x"]}}}, "value arguments only"),
        ({"args": {"a": {"colour": 1}}}, "args.a: unknown key(s) colour"),
        ({"depends": [{"pkg": "x"}]}, "unknown key(s) pkg"),
        ({"exclude": ["("]}, "exclude"),
        ({"quiet_s": 0}, "must be > 0"),
    ],
)
def test_descriptor_refuses(tmp_path, change, message):
    path = write_pipeline(tmp_path, **change)
    with pytest.raises(pipelines.ProjectError, match=__import__("re").escape(message)):
        pipelines.load_descriptor(path, "thing")


def test_descriptor_needs_its_launch_file_beside_it(tmp_path):
    path = write_pipeline(tmp_path)
    (tmp_path / "thing.launch.py").unlink()
    with pytest.raises(pipelines.ProjectError, match="does not exist"):
        pipelines.load_descriptor(path, "thing")
    path.write_text(yaml.safe_dump({**DESCRIPTOR, "launch": "../x.launch.py"}))
    with pytest.raises(pipelines.ProjectError, match="next to the descriptor"):
        pipelines.load_descriptor(path, "thing")


def test_version_follows_the_launch_file(tmp_path):
    path = write_pipeline(tmp_path)
    before = pipelines.load_descriptor(path, "thing").version
    (tmp_path / "thing.launch.py").write_text("# changed\n")
    assert pipelines.load_descriptor(path, "thing").version != before


def test_discovery_project_and_ament_index(tmp_path):
    prefix = make_prefix(tmp_path / "install", {"lctk_pipelines": ["velo", "video"]})
    other = make_prefix(tmp_path / "opt", {"vendor": ["velo"], "plain_pkg": []})
    project_dir = tmp_path / "proj"
    write_pipeline(project_dir / "pipelines", "mine")
    prefixes = [prefix, other]
    listed = pipelines.list_pipelines(project_dir, prefixes)
    assert set(listed) == {
        "mine",
        "lctk_pipelines/velo",
        "lctk_pipelines/video",
        "vendor/velo",
    }
    assert pipelines.find_pipeline("mine", project_dir, prefixes).name == "mine"
    found = pipelines.find_pipeline("vendor/velo", project_dir, prefixes)
    assert found.path == other / "share/vendor/pipelines/velo.yaml"
    with pytest.raises(
        pipelines.ProjectError, match="did you mean lctk_pipelines/velo"
    ):
        pipelines.find_pipeline("velo", project_dir, prefixes)
    with pytest.raises(pipelines.ProjectError, match="not installed or not sourced"):
        pipelines.find_pipeline("nope/velo", project_dir, prefixes)
    with pytest.raises(pipelines.ProjectError, match=r"it has: lctk_pipelines/velo"):
        pipelines.find_pipeline("lctk_pipelines/nope", project_dir, prefixes)
    with pytest.raises(pipelines.ProjectError, match="name it"):
        pipelines.find_pipeline("a/b/c", project_dir, prefixes)


def test_missing_depends_name_the_install(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_DISTRO", "humble")
    prefix = make_prefix(tmp_path / "opt", {"some_driver": []})
    d = pipelines.load_descriptor(write_pipeline(tmp_path / "p"), "thing")
    assert pipelines.missing_depends(d, [prefix]) == [
        "pipeline thing needs package 'vendor_driver', which is not installed: ask vendor"
    ]
    lines = pipelines.missing_depends(d, [])
    assert "sudo apt install ros-humble-some-driver" in lines[0]


def test_bind_args(tmp_path):
    d = pipelines.load_descriptor(write_pipeline(tmp_path / "p"), "thing")
    pcap = tmp_path / "a.pcap"
    pcap.write_bytes(b"x")
    bound = pipelines.bind_args(
        d, {"pcap": "a.pcap", "model": "VLP32C"}, lambda t: tmp_path / t
    )
    assert bound.gaps == []
    assert bound.values == {"pcap": str(pcap), "model": "VLP32C", "sensor": "lidar"}
    assert bound.files == {"pcap": pcap}
    assert pipelines.launch_arguments(bound) == [
        "model:=VLP32C",
        f"pcap:={pcap}",
        "sensor:=lidar",
    ]
    bad = pipelines.bind_args(
        d,
        {"pcap": "missing.pcap", "model": "HDL64", "colour": 1},
        lambda t: tmp_path / t,
    )
    assert any("takes no argument 'colour'" in g for g in bad.gaps)
    assert any("not one of VLP16, VLP32C" in g for g in bad.gaps)
    assert any("no file at" in g for g in bad.gaps)
    assert any(
        "needs argument 'model'" in g
        for g in pipelines.bind_args(d, {"pcap": "a.pcap"}, lambda t: tmp_path / t).gaps
    )


def test_hasher_reads_each_file_once(tmp_path, monkeypatch):
    data = tmp_path / "data"
    data.mkdir()
    (data / "a.png").write_bytes(b"one")
    (data / "b.png").write_bytes(b"two")
    cache = tmp_path / "hashes.json"
    hasher = pipelines.FileHasher(cache)
    first = hasher.hash(data / "a.png")
    folder = hasher.hash(data)
    hasher.save()
    reads = []
    original = Path.open

    def counting_open(self, *args, **kwargs):
        reads.append(self)
        return original(self, *args, **kwargs)

    again = pipelines.FileHasher(cache)
    monkeypatch.setattr(Path, "open", counting_open)
    assert again.hash(data / "a.png") == first and again.hash(data) == folder
    assert reads == []  # unchanged (path, size, mtime): nothing reread
    (data / "b.png").write_bytes(b"three")
    reads.clear()
    assert again.hash(data) != folder
    assert reads == [data / "b.png"]


def test_cache_key_is_content_not_path(tmp_path):
    d = pipelines.load_descriptor(write_pipeline(tmp_path / "p"), "thing")
    for place in ("x", "y"):
        (tmp_path / place).mkdir()
        (tmp_path / place / "a.pcap").write_bytes(b"same")
    hasher = pipelines.FileHasher(tmp_path / "h.json")

    def key(place, **args):
        bound = pipelines.bind_args(
            d,
            {"pcap": f"{place}/a.pcap", "model": "VLP32C", **args},
            lambda t: tmp_path / t,
        )
        return pipelines.cache_key(
            d, bound, {k: hasher.hash(p) for k, p in bound.files.items()}
        )

    assert key("x") == key("y")  # moved data, same content: same cache entry
    assert key("x") != key("x", sensor="top")
    (tmp_path / "y" / "a.pcap").write_bytes(b"other")
    assert key("x") != key("y")


def test_record_exclude(tmp_path):
    d = pipelines.load_descriptor(
        write_pipeline(tmp_path, exclude=[".*/velodyne_packets"]), "thing"
    )
    pattern = __import__("re").compile(pipelines.record_exclude(d))
    for topic in (
        "/rosout",
        "/a/image_raw/compressed",
        "/a/image_raw/theora",
        "/l/velodyne_packets",
    ):
        assert pattern.match(topic), topic
    for topic in ("/a/image_raw", "/a/camera_info", "/l/pointcloud_raw"):
        assert not pattern.match(topic), topic


# --- the project side ----------------------------------------------------------------

RIG = {
    "rig": {"top": {"type": "lidar", "model": "vlp32c"}, "cam": {"type": "camera"}},
    "targets": ["hollow_1000_aruco_4_v1"],
    "recordings": {
        "walk": {
            "pipeline": "lctk_pipelines/thing",
            "args": {"pcap": "data://walk/lidar.pcap", "model": "VLP32C"},
        },
        "live": {"live": "auto"},
    },
}


def test_project_parses_pipeline_recordings(tmp_path):
    p = project.parse_project(RIG, tmp_path)
    walk = p.recordings["walk"]
    assert walk.kind == "pipeline" and walk.pipeline == "lctk_pipelines/thing"
    assert walk.args == {"pcap": "data://walk/lidar.pcap", "model": "VLP32C"}
    assert p.calibrate.recordings == ("walk",)  # offline by default, live excluded
    with pytest.raises(
        project.ProjectError, match="only a pipeline recording takes args"
    ):
        project.parse_project(
            {**RIG, "recordings": {"w": {"bag": "x", "args": {"a": 1}}}}, tmp_path
        )
    with pytest.raises(project.ProjectError, match="single value"):
        project.parse_project(
            {**RIG, "recordings": {"w": {"pipeline": "x", "args": {"a": [1]}}}},
            tmp_path,
        )


@pytest.fixture
def pipeline_project(tmp_path, monkeypatch):
    prefix = make_prefix(tmp_path / "install", {"lctk_pipelines": ["thing"]})
    data = tmp_path / "data" / "walk"
    data.mkdir(parents=True)
    (data / "lidar.pcap").write_bytes(b"packets")
    project_dir = tmp_path / "proj"
    project_dir.mkdir()
    (project_dir / "lctk.yaml").write_text(yaml.safe_dump(RIG))
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(prefix))
    monkeypatch.setenv("LCTK_DATA_ROOT", str(tmp_path / "data"))
    monkeypatch.setenv("ROS_DISTRO", "humble")
    return project_dir


def test_resolve_pipeline_before_preprocessing(pipeline_project):
    p = project.load_project(pipeline_project)
    r = resolve_one(p, load_local(p.directory), "walk")
    assert r.needs_preprocess and r.job is not None
    assert r.location == f".lctk/cache/pipelines/{r.job.key}"
    assert any("some_driver" in g for g in r.gaps)
    assert any("time is 'guessed'" in w for w in r.warnings)
    assert set(r.job.inputs) == {"pcap"}
    facts = r.job.lock_facts()
    assert facts["args"] == {"model": "VLP32C", "pcap": "data://walk/lidar.pcap"}
    assert facts["cache_key"] == r.job.key


def test_plan_reports_preprocessing_and_missing_drivers(pipeline_project, capsys):
    code = cli.main(["--project", str(pipeline_project), "plan"])
    out = capsys.readouterr().out
    assert code == 1  # a missing driver blocks
    assert "walk (pipeline: lctk_pipelines/thing)" in out
    assert (
        "preprocess\n  walk: needed (pipeline lctk_pipelines/thing, time guessed" in out
    )
    assert "sudo apt install ros-humble-some-driver" in out
    assert "vendor_driver', which is not installed: ask vendor" in out
    assert "warnings\n  - walk: time is 'guessed'" in out
    # Nothing was preprocessed, so nothing is locked yet.
    lock = yaml.safe_load((pipeline_project / "lctk.lock").read_text())
    assert lock["recordings"] == {}


def test_plan_needs_preprocessing_when_drivers_exist(
    pipeline_project, tmp_path, monkeypatch, capsys
):
    drivers = make_prefix(tmp_path / "opt", {"some_driver": [], "vendor_driver": []})
    monkeypatch.setenv("AMENT_PREFIX_PATH", f"{tmp_path / 'install'}:{drivers}")
    assert cli.main(["--project", str(pipeline_project), "plan"]) == 0
    out = capsys.readouterr().out
    assert "calibrate\n  needed (after preprocessing)" in out
    assert "gaps" not in out


def test_project_local_pipeline_wins_its_bare_name(pipeline_project, capsys):
    shipped = pipeline_project.parent / "install/share/lctk_pipelines/pipelines"
    local = pipeline_project / "pipelines"
    local.mkdir()
    for f in shipped.iterdir():
        (local / f.name.replace("thing", "mine")).write_text(
            f.read_text().replace("thing", "mine")
        )
    raw = yaml.safe_load((pipeline_project / "lctk.yaml").read_text())
    raw["recordings"]["walk"]["pipeline"] = "mine"
    (pipeline_project / "lctk.yaml").write_text(yaml.safe_dump(raw))
    p = project.load_project(pipeline_project)
    r = resolve_one(p, load_local(p.directory), "walk")
    assert r.job.descriptor.path == local / "mine.yaml"
    cli.main(["--project", str(pipeline_project), "pipelines"])
    out = capsys.readouterr().out
    assert "mine (model, pcap, sensor?) time guessed" in out


def test_check_output_against_publishes(pipeline_project, tmp_path):
    from lctk_project.preprocess import check_output

    p = project.load_project(pipeline_project)
    job = resolve_one(p, load_local(p.directory), "walk").job
    bag = tmp_path / "bag"
    bag.mkdir()

    def metadata(count):
        entry = {
            "topic_metadata": {
                "name": "/l/points",
                "type": "sensor_msgs/msg/PointCloud2",
            },
            "message_count": count,
        }
        info = {"rosbag2_bagfile_information": {"topics_with_message_count": [entry]}}
        (bag / "metadata.yaml").write_text(yaml.safe_dump(info))

    metadata(0)
    assert check_output(job, bag) == [
        "no sensor_msgs/msg/PointCloud2 messages were recorded"
    ]
    metadata(12)
    assert check_output(job, bag) == []


def test_version_follows_included_siblings(tmp_path):
    path = write_pipeline(tmp_path)
    (tmp_path / "part.launch.py").write_text("# part\n")
    (tmp_path / "unrelated.launch.py").write_text("# other\n")
    (tmp_path / "thing.launch.py").write_text("include('part.launch.py')\n")
    before = pipelines.load_descriptor(path, "thing").version
    (tmp_path / "unrelated.launch.py").write_text("# changed\n")
    assert pipelines.load_descriptor(path, "thing").version == before
    (tmp_path / "part.launch.py").write_text("# changed\n")
    assert pipelines.load_descriptor(path, "thing").version != before


def test_manifest_passes_a_lidar_bbox(tmp_path):
    from lctk_project import discovery
    from lctk_project.discovery import TopicInfo
    from lctk_project.manifest import session_manifest

    share = tmp_path / "share"
    (share / "config/targets").mkdir(parents=True)
    (share / "config/targets/hollow_1000_aruco_4_v1.json5").write_text("{}")
    (share / "config/board/hollow_1000").mkdir(parents=True)
    (share / "config/board/hollow_1000/velodyne.json5").write_text("{}")
    (tmp_path / "box.json5").write_text("{}")
    raw = {**RIG, "rig": {**RIG["rig"], "top": {"type": "lidar", "bbox": "box.json5"}}}
    p = project.parse_project(raw, tmp_path)
    sensors = {
        "top": TopicInfo("/l", discovery.POINT_CLOUD, "top"),
        "cam": TopicInfo("/c/image_raw", discovery.IMAGE, "cam"),
    }
    m = session_manifest(
        p, "walk", {"kind": "live"}, sensors, tmp_path, load_local(tmp_path), share
    )
    assert m["devices"]["lidars"]["top"]["bbox_config"] == str(tmp_path / "box.json5")
    raw["rig"]["top"]["bbox"] = "missing.json5"
    p = project.parse_project(raw, tmp_path)
    with pytest.raises(project.ProjectError, match="bbox"):
        session_manifest(
            p, "walk", {"kind": "live"}, sensors, tmp_path, load_local(tmp_path), share
        )


def test_number_arguments(tmp_path):
    args = {**DESCRIPTOR["args"], "fps": {"kind": "number"}}
    d = pipelines.load_descriptor(write_pipeline(tmp_path / "p", args=args), "thing")
    (tmp_path / "a.pcap").write_bytes(b"x")
    given = {"pcap": "a.pcap", "model": "VLP32C"}

    def bind(**extra):
        return pipelines.bind_args(d, {**given, **extra}, lambda t: tmp_path / t)

    assert "fps" not in bind().values  # optional, no default: not passed
    assert bind(fps=7.5).values["fps"] == "7.5"
    for bad in ("0", "-3", "fast", "nan", "inf"):
        assert any("not a number above zero" in g for g in bind(fps=bad).gaps), bad

    args["fps"] = {"kind": "number", "default": "zero"}
    with pytest.raises(project.ProjectError, match="not a number above zero"):
        pipelines.load_descriptor(write_pipeline(tmp_path / "q", args=args), "thing")
