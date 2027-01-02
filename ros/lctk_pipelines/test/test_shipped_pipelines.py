"""The shipped pipelines: every descriptor is valid, its launch file loads and takes
exactly the descriptor's arguments; and image_folder_publisher's file rules."""

from __future__ import annotations

import importlib.util
import itertools
from pathlib import Path

import pytest
from launch.actions import DeclareLaunchArgument
from lctk_pipelines.image_folder import list_images, read_camera_info, stamp_of
from lctk_project.pipelines import load_descriptor

PIPELINES = Path(__file__).resolve().parents[1] / "pipelines"
DESCRIPTORS = sorted(PIPELINES.glob("*.yaml"))
SAMPLE_INFO = (
    Path(__file__).resolve().parents[3]
    / "sessions/sample3-hollow-velodyne/camera_info.yaml"
)


def test_the_expected_pipelines_ship():
    assert [p.stem for p in DESCRIPTORS] == [
        "image_folder",
        "pcap_avi",
        "seyond_pcap",
        "velodyne_pcap",
        "video",
    ]


@pytest.mark.parametrize("path", DESCRIPTORS, ids=lambda p: p.stem)
def test_descriptor_matches_its_launch_file(path):
    descriptor = load_descriptor(path, f"lctk_pipelines/{path.stem}")
    spec = importlib.util.spec_from_file_location(path.stem, descriptor.launch)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    launch = module.generate_launch_description()
    # Its own declarations only: an included pipeline's arguments are set by it.
    declared = {
        e.name: e.default_value
        for e in launch.entities
        if isinstance(e, DeclareLaunchArgument)
    }
    assert set(declared) == set(descriptor.args)
    for name, arg in descriptor.args.items():
        # A required argument has no default in the launch file either, so a
        # pipeline started by hand fails the same way lctk would refuse it.
        assert (declared[name] is None) == arg.required, name
    assert all(dep.package != "lctk_launch" for dep in descriptor.depends)


def test_stamps_from_file_names(tmp_path):
    assert stamp_of(Path("1700000000.5.png")) == 1_700_000_000_500_000_000
    assert stamp_of(Path("1700000000.000000001.png")) == 1_700_000_000_000_000_001
    assert stamp_of(Path("1700000000123456789.jpg")) == 1_700_000_000_123_456_789
    assert stamp_of(Path("frame_0001.png")) is None
    assert stamp_of(Path("12.png")) is None  # too short to be nanoseconds since 1970
    for name in ("1700000002.0.png", "1700000001.0.jpg", "notes.png", "readme.txt"):
        (tmp_path / name).write_bytes(b"")
    images, skipped = list_images(tmp_path)
    assert [p.name for _, p in images] == ["1700000001.0.jpg", "1700000002.0.png"]
    assert skipped == 1


def test_camera_info_yaml(tmp_path):
    info = read_camera_info(SAMPLE_INFO)
    assert (info["width"], info["height"]) == (1920, 1080)
    assert len(info["k"]) == 9 and len(info["p"]) == 12 and len(info["d"]) == 5
    bad = tmp_path / "bad.yaml"
    bad.write_text("image_width: 1\n")
    with pytest.raises(ValueError, match="not a camera_info YAML"):
        read_camera_info(bad)


def test_decimate_keeps_evenly_spaced_images():
    from lctk_pipelines.image_folder import decimate

    # 30 Hz with +-3 ms jitter, 2 s: 10 fps keeps every third, no bunching.
    period = 1_000_000_000 // 30
    jitter = [0, 3, -2, 1, -3, 2] * 10
    images = [
        (i * period + j * 1_000_000, Path(f"{i}.png")) for i, j in enumerate(jitter)
    ]
    kept = decimate(images, 10.0)
    assert 19 <= len(kept) <= 21
    gaps = [b[0] - a[0] for a, b in itertools.pairwise(kept)]
    assert all(80e6 <= g <= 120e6 for g in gaps), gaps
    assert decimate(images, 0) == images
    assert decimate(images, 100.0) == images  # above the source rate: nothing dropped


def test_video_fps_drops_frames_in_gstreamer():
    spec = importlib.util.spec_from_file_location(
        "video_launch", PIPELINES / "video.launch.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert "videorate" not in module.gst_pipeline("a.avi", "decodebin", "")
    line = module.gst_pipeline("a.avi", "decodebin", "10")
    assert (
        "videoconvert ! videorate drop-only=true ! video/x-raw,format=RGB,framerate=10/1"
        in line
    )
    assert "framerate=2997/100" in module.gst_pipeline("a.avi", "decodebin", "29.97")
    with pytest.raises(ValueError):
        module.gst_pipeline("a.avi", "decodebin", "0")
