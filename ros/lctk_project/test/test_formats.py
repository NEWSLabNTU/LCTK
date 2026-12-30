"""Anchor, placement and the autoware / tf / urdf formats (no ROS graph)."""

from __future__ import annotations

import json
import math

import numpy as np
import pytest
from lctk_project import exporting, formats, project
from lctk_project.formats import rpy_to_matrix, transform

KIT = """\
# the vehicle's sensor kit
sensor_kit_base_link:
  velodyne_top_base_link:  # measured with a tape
    x: 0.9
    y: 0.0
    z: 2.0
    roll: 0.0
    pitch: 0.0
    yaw: 0.0
  camera0/camera_link:
    x: 1.0
    y: 0.1
    z: 1.8
    roll: 0.0
    pitch: 0.0
    yaw: 0.0
"""

# Truth in the reference (top lidar) frame: a second lidar and an optical camera.
T_FRONT = transform(rpy_to_matrix(0.0, 0.05, 0.3), [1.5, 0.2, -0.4])
OPTICAL = transform(rpy_to_matrix(-math.pi / 2, 0.0, -math.pi / 2), [0.0, 0.0, 0.0])
T_CAM = transform(rpy_to_matrix(0.0, 0.1, -0.2), [0.3, -0.1, -0.2]) @ OPTICAL


def solution() -> dict:
    return {
        "reference": "top",
        "frames": {"top": "velodyne_top", "front": "front_lidar", "cam": "cam_optical"},
        "kinds": {"top": "lidar", "front": "lidar", "cam": "camera"},
        "poses": {
            "top": np.eye(4).tolist(),
            "front": T_FRONT.tolist(),
            "cam": T_CAM.tolist(),
        },
        "sigma_rotation_deg": {"front": 0.05, "cam": 0.1},
        "sigma_translation_m": {"front": 0.002, "cam": 0.004},
        "verdict": {"level": "usable", "reasons": []},
    }


RIG = {
    "rig": {
        "top": {"type": "lidar"},
        "front": {"type": "lidar"},
        "cam": {"type": "camera"},
    },
    "targets": ["solid_600_aruco_1_v1"],
    "recordings": {"walk1": {"bag": "x"}},
}


def make(tmp_path, **changes) -> project.Project:
    return project.parse_project({**RIG, **changes}, tmp_path)


def run_dir(tmp_path, sol=None):
    run = tmp_path / "runs" / "r1"
    run.mkdir(parents=True)
    (run / "solution.json").write_text(json.dumps(sol or solution()))
    return run


@pytest.mark.parametrize(
    ("changes", "message"),
    [
        ({"anchor": {"sensor": "nope", "from": "value"}}, "not in rig"),
        ({"anchor": {"sensor": "top", "from": "gps"}}, "anchor.from must be"),
        ({"anchor": {"sensor": "top", "from": "autoware"}}, "add that export"),
        ({"anchor": {"sensor": "top", "from": "urdf"}}, "needs anchor.file"),
        (
            {"anchor": {"sensor": "top", "from": "value", "value": {"xyz": [0, 0]}}},
            "rpy",
        ),
        ({"export": {"rosbag": {}}}, "unknown key"),
        ({"export": {"autoware": {"sensor_kit": "k.yaml"}}}, "map each sensor"),
        ({"export": {"tf": {"file": "x.txt"}}}, "must end in"),
    ],
)
def test_config_refuses(tmp_path, changes, message):
    with pytest.raises(project.ProjectError, match=message):
        make(tmp_path, **changes)


def test_place_with_a_value_anchor(tmp_path):
    anchor_t = transform(rpy_to_matrix(0.0, 0.0, 0.1), [0.9, 0.0, 2.0])
    p = make(
        tmp_path,
        anchor={
            "sensor": "top",
            "parent": "base_link",
            "from": "value",
            "value": {"xyz": [0.9, 0.0, 2.0], "rpy": [0.0, 0.0, 0.1]},
        },
    )
    parent, pose = formats.anchor_pose(
        p.anchor,
        p.exports,
        solution()["frames"],
        solution()["kinds"],
        exporting.resolve_path(p),
    )
    placed = formats.place(solution(), p.anchor, pose, parent)
    assert placed.parent == "base_link"
    assert np.allclose(placed.poses["top"], anchor_t)
    assert np.allclose(placed.poses["front"], anchor_t @ T_FRONT)


def test_place_without_anchor_keeps_reference_frame():
    placed = formats.place(solution(), None, None, None)
    assert placed.parent == "velodyne_top"
    assert np.allclose(placed.poses["front"], T_FRONT)


def autoware_project(tmp_path):
    (tmp_path / "kit.yaml").write_text(KIT)
    return make(
        tmp_path,
        anchor={"sensor": "top", "from": "autoware"},
        export={
            "autoware": {
                "sensor_kit": "kit.yaml",
                "frames": {
                    "top": "velodyne_top_base_link",
                    "front": "front_lidar_base_link",
                    "cam": "camera0/camera_link",
                },
            }
        },
    )


def test_autoware_round_trip_keeps_anchor_and_comments(tmp_path):
    p = autoware_project(tmp_path)
    run = run_dir(tmp_path)
    (rendered,) = exporting.render_all(p, run)
    names = {c.name: c for c in rendered.changes}
    assert "velodyne_top_base_link" not in names  # the anchor is never rewritten
    assert names["front_lidar_base_link"].rotation_deg is None  # new entry
    assert (
        names["camera0/camera_link"].rotation_deg > 1.0
    )  # differs from the tape value
    assert formats.write(rendered) is True
    text = (tmp_path / "kit.yaml").read_text()
    assert "# measured with a tape" in text
    assert (tmp_path / "kit.yaml.bak").read_text() == KIT
    # Read back: kit -> camera_link equals kit -> top @ T(top -> optical) @ inv(link -> optical).
    import yaml

    kit = yaml.safe_load(text)["sensor_kit_base_link"]
    t_kit_top = transform(np.eye(3), [0.9, 0.0, 2.0])
    expected = t_kit_top @ T_CAM @ formats.invert(formats.optical_in_camera_link())
    got = formats._entry_to_transform(kit["camera0/camera_link"])
    assert np.allclose(got, expected, atol=1e-5)
    got_front = formats._entry_to_transform(kit["front_lidar_base_link"])
    assert np.allclose(got_front, t_kit_top @ T_FRONT, atol=1e-5)
    # A second render finds nothing to change.
    (again,) = exporting.render_all(p, run)
    assert again.unchanged()
    assert all(c.rotation_deg < 1e-4 for c in again.changes)


def test_autoware_needs_the_kit_frame_as_parent(tmp_path):
    (tmp_path / "kit.yaml").write_text(KIT)
    p = make(
        tmp_path,
        export={"autoware": {"sensor_kit": "kit.yaml", "frames": {"front": "f"}}},
    )
    with pytest.raises(project.ProjectError, match="anchor the rig to the kit frame"):
        exporting.render_all(p, run_dir(tmp_path))


@pytest.mark.parametrize("name", ["tf.yaml", "tf.launch.py"])
def test_tf_export(tmp_path, name):
    p = make(tmp_path, export={"tf": {"file": f"exports/{name}"}})
    run = run_dir(tmp_path)
    (rendered,) = exporting.render_all(p, run)
    assert {c.name for c in rendered.changes} == {"front_lidar", "cam_optical"}
    formats.write(rendered)
    if name.endswith(".yaml"):
        back = formats.read_tf_yaml(tmp_path / "exports" / name)
        parent, t = back["cam_optical"]
        assert parent == "velodyne_top"
        assert np.allclose(t, T_CAM, atol=1e-6)
    else:
        text = (tmp_path / "exports" / name).read_text()
        assert '"--child-frame-id", "front_lidar"' in text
        compile(text, name, "exec")


def test_urdf_export_round_trip_and_anchor(tmp_path):
    p = make(tmp_path, export={"urdf": {"file": "exports/sensors.urdf.xacro"}})
    run = run_dir(tmp_path)
    (rendered,) = exporting.render_all(p, run)
    formats.write(rendered)
    joints = formats.read_urdf_joints(tmp_path / "exports" / "sensors.urdf.xacro")
    assert np.allclose(joints["front_lidar"][1], T_FRONT, atol=1e-6)
    # The robot's URDF can anchor the rig.
    (tmp_path / "robot.urdf").write_text(
        '<robot name="r"><joint name="j" type="fixed"><parent link="base_link"/>'
        '<child link="velodyne_top"/><origin xyz="1 0 2" rpy="0 0 0"/></joint></robot>'
    )
    anchored = make(
        tmp_path,
        anchor={
            "sensor": "top",
            "from": "urdf",
            "file": "robot.urdf",
            "parent": "base_link",
        },
        export={"urdf": {"file": "exports/sensors.urdf.xacro"}},
    )
    (rendered,) = exporting.render_all(anchored, run)
    assert rendered.text.count('<parent link="base_link"/>') == 3


def test_change_reports_sigmas():
    change = formats.Change("cam", "c", 0.3, 0.008, 0.1, 0.004)
    assert change.describe() == "c: 0.300 deg, 8.0 mm (3.0 sigma)"


def test_export_records_lock(tmp_path):
    p = make(tmp_path, export={"tf": {"file": "exports/tf.yaml"}})
    run = run_dir(tmp_path)
    exporting.export_all(p, run)
    from lctk_project.lock import read_lock

    entry = read_lock(p.lock_path)["exports"]["tf"]
    assert entry["run"] == "r1" and entry["sha256"].startswith("sha256:")
