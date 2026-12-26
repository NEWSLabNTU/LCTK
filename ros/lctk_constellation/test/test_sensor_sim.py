"""Sensor-level rendering (Constellation #16): what the detectors will be fed."""

from pathlib import Path

import cv2
import numpy as np
import pytest
from lctk_constellation import geometry, sensor_sim, sim

TARGET = (
    Path(__file__).resolve().parents[2]
    / "lctk_launch/config/targets/solid_600_aruco_1_v1.json5"
)
lctk_target = pytest.importorskip("lctk_target")


@pytest.fixture(scope="module")
def scene():
    return sim.default_scene(seed=0, top_ring_spacing_deg=1.33)


def _in_view_times(camera, traj):
    for t in np.arange(0, traj.duration(), 0.5):
        pose = geometry.invert(camera.pose) @ traj.pose(t)
        c = camera.camera_matrix @ pose[:3, 3]
        if pose[2, 3] > 1 and 100 < c[0] / c[2] < 1180 and 100 < c[1] / c[2] < 620:
            yield t, pose


def test_rendered_marker_decodes_with_the_targets_corner_order(scene):
    target = lctk_target.load_target(TARGET)
    texture, mask, plane_to_px = sensor_sim._marker_texture(target)
    camera = next(s for s in scene.sensors if s.name == "left_camera")
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)
    marker_id, corners = next(iter(target.marker_corners_by_id.items()))
    checked = 0
    for _, pose in _in_view_times(camera, scene.trajectories["board"]):
        image = sensor_sim.render_camera(
            camera,
            pose,
            texture,
            mask,
            plane_to_px,
            np.random.default_rng(0),
            sensor_sim.RenderOptions(),
        )
        found, ids, _ = cv2.aruco.detectMarkers(image, dictionary)
        assert ids is not None and marker_id in ids.ravel()
        pts = (pose[:3, :3] @ np.array(corners).T).T + pose[:3, 3]
        proj = (camera.camera_matrix @ pts.T).T
        proj = proj[:, :2] / proj[:, 2:]
        assert np.abs(found[0][0] - proj).max() < 2.0
        checked += 1
        if checked == 3:
            break
    assert checked == 3


def test_spinning_lidar_hits_the_board_with_per_point_times(scene):
    lidar = next(s for s in scene.sensors if s.name == "top_lidar")
    traj = scene.trajectories["board"]
    opts = sensor_sim.RenderOptions(warmup_s=0.0)
    t = traj.start + 10.0
    pts, rel = sensor_sim.render_lidar(
        lidar, traj, 0.6, t, np.random.default_rng(0), opts
    )
    board = geometry.invert(lidar.pose) @ traj.pose(t)
    near = np.linalg.norm(pts - board[:3, 3], axis=1) < 0.4
    assert near.sum() > 20
    assert 0.0 <= rel.min() and rel.max() < 0.1


def test_two_boards_render_into_one_frame_and_one_sweep():
    """Constellation #31: with two holders, a camera frame shows both markers and a
    sweep hits both plates, the nearer one hiding what is behind it."""
    scene = sim.two_board_scene(seed=2)
    left = next(s for s in scene.sensors if s.name == "left_camera")
    top = next(s for s in scene.sensors if s.name == "top_lidar")
    target = lctk_target.load_target(str(TARGET))
    textures = [sensor_sim._marker_texture(target)] * 2
    trajs = [scene.trajectories[b.name] for b in scene.boards]
    sides = [b.side for b in scene.boards]
    opts = sensor_sim.RenderOptions(
        pixel_noise=0.0, lidar_range_noise=0.0, warmup_s=0.0
    )
    rng = np.random.default_rng(0)
    both = 0
    for t in np.arange(5.0, 60.0, 2.0):
        poses = [geometry.invert(left.pose) @ tr.pose(t) for tr in trajs]
        image = sensor_sim.render_camera(
            left, poses, *(list(x) for x in zip(*textures)), rng, opts
        )
        _, ids, _ = cv2.aruco.detectMarkers(
            image, cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)
        )
        if ids is not None and len(ids) == 2:
            both += 1
            pts, _ = sensor_sim.render_lidar(top, trajs, sides, t, rng, opts)
            inv = geometry.invert(top.pose)
            for tr, side in zip(trajs, sides):
                board = inv @ tr.pose(t)
                local = (pts - board[:3, 3]) @ board[:3, :3]
                on = (np.abs(local[:, 2]) < 0.02) & (
                    np.abs(local[:, 0]) + np.abs(local[:, 1]) <= side / np.sqrt(2)
                )
                assert on.sum() > 0
    assert both >= 3
