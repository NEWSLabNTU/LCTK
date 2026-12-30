"""Run directories, reuse, and live takes (no ROS graph)."""

from __future__ import annotations

import json

from lctk_project import project, runs
from lctk_project.local import load_local
from lctk_project.resolve import Resolved, list_takes, resolve_one, takes_dir

RIG = {
    "rig": {"top": {"type": "lidar"}, "cam": {"type": "camera"}},
    "targets": ["solid_600_aruco_1_v1"],
    "recordings": {"walk1": {"bag": "bags/walk1"}, "live": {"live": "auto"}},
}


def make(tmp_path, **changes):
    return project.parse_project({**RIG, **changes}, tmp_path)


def test_fingerprint_tracks_inputs_not_names_of_runs(tmp_path):
    p = make(tmp_path)
    r = [
        Resolved(
            name="walk1", kind="bag", location="bags/walk1", fingerprint="sha256:a"
        )
    ]
    base = runs.run_fingerprint(p, r)
    assert base == runs.run_fingerprint(make(tmp_path), r)
    changed = make(tmp_path, calibrate={"reference": "top"})
    assert runs.run_fingerprint(changed, r) != base
    r2 = [
        Resolved(
            name="walk1", kind="bag", location="bags/walk1", fingerprint="sha256:b"
        )
    ]
    assert runs.run_fingerprint(p, r2) != base


def test_up_to_date_needs_a_final_run_with_the_same_fingerprint(tmp_path):
    p = make(tmp_path)
    assert runs.up_to_date(p, "sha256:x") is None
    run = runs.new_run_dir(p)
    runs.point_latest(p, run)
    runs.write_run_info(run, {"fingerprint": "sha256:x", "status": "failed"})
    assert runs.up_to_date(p, "sha256:x") is None
    runs.write_run_info(run, {"fingerprint": "sha256:x", "status": "final"})
    assert runs.up_to_date(p, "sha256:x") == run
    assert runs.up_to_date(p, "sha256:y") is None
    later = runs.new_run_dir(p)
    runs.point_latest(p, later)
    assert runs.latest_run(p) == later and later != run


def test_missing_bag_is_a_gap_not_a_crash(tmp_path):
    p = make(tmp_path)
    resolved = resolve_one(p, load_local(tmp_path), "walk1")
    assert resolved.gaps and "no recording at" in resolved.gaps[0]


def test_takes(tmp_path):
    p = make(tmp_path)
    local = load_local(tmp_path)
    assert "no recorded takes" in resolve_one(p, local, "live@latest").gaps[0]
    for stamp in ("2027-01-01T00-00-00Z", "2027-01-02T00-00-00Z"):
        take = takes_dir(p) / f"live@{stamp}"
        take.mkdir(parents=True)
        (take / "metadata.yaml").write_text(
            "rosbag2_bagfile_information:\n  topics_with_message_count: []\n"
        )
    assert [t.name for t in list_takes(p, "live")][-1] == "live@2027-01-02T00-00-00Z"
    assert "no such take" in resolve_one(p, local, "live@nope").gaps[0]


def test_verdict_line(tmp_path):
    (tmp_path / "solution.json").write_text(
        json.dumps({"verdict": {"level": "usable with warnings", "reasons": ["x"]}})
    )
    assert runs.verdict_line(tmp_path) == "usable with warnings\n    - x"
