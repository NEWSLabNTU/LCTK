"""Constellation joint solve on simulated scenes with ground truth (#2, #9-#12, #150)."""

import json

import numpy as np
import pytest
from lctk_constellation import export, geometry, observations, quality, sim
from lctk_constellation.solve import SolveOptions, solve

OFFSETS = {"front_lidar": 0.08, "left_camera": -0.12, "right_camera": 0.15}


def _errors(solution, truth, reference="top_lidar"):
    rel = truth.relative(reference)
    out = {}
    for name in solution.poses:
        if name == reference:
            continue
        out[name] = (
            geometry.rotation_angle_deg(solution.poses[name], rel[name]),
            geometry.translation_error(solution.poses[name], rel[name]),
            abs(
                solution.offsets[name]
                - (truth.offsets[name] - truth.offsets[reference])
            ),
        )
    return out


@pytest.fixture(scope="module", params=[4, 5])
def solved(request):
    sensors, obs, truth = sim.simulate(
        sim.default_scene(seed=request.param, offsets=OFFSETS)
    )
    return sensors, obs, truth, solve(sensors, obs, SolveOptions(reference="top_lidar"))


def test_joint_solve_recovers_poses_and_clock_offsets(solved):
    _, _, truth, solution = solved
    for name, (rot, trans, off) in _errors(solution, truth).items():
        assert rot < 0.15, f"{name}: rotation error {rot:.3f} deg"
        assert trans < 0.012, f"{name}: translation error {trans * 1000:.1f} mm"
        assert off < 0.012, f"{name}: clock offset error {off * 1000:.1f} ms"


def test_reported_sigma_is_not_overconfident(solved):
    _, _, truth, solution = solved
    for name, (rot, trans, _) in _errors(solution, truth).items():
        assert rot < 4 * solution.sigma_rotation_deg[name] + 0.02, name
        assert trans < 4 * solution.sigma_translation_m[name] + 0.002, name


def test_cameras_without_shared_view_are_calibrated_through_the_graph(solved):
    _, _, truth, solution = solved
    t = solution.transform("left_camera", "right_camera")
    gt = geometry.invert(truth.poses["left_camera"]) @ truth.poses["right_camera"]
    assert geometry.rotation_angle_deg(t, gt) < 0.2
    assert geometry.translation_error(t, gt) < 0.015


def test_outliers_are_rejected():
    sensors, obs, truth = sim.simulate(
        sim.default_scene(seed=4, offsets=OFFSETS, outlier_fraction=0.1)
    )
    solution = solve(sensors, obs, SolveOptions(reference="top_lidar"))
    assert solution.rejected_blocks + solution.stats["dropped_detections"] > 0
    for name, (rot, trans, _) in _errors(solution, truth).items():
        assert rot < 0.2, name
        assert trans < 0.015, name


def test_collinear_walk_is_flagged():
    sensors, obs, _ = sim.simulate(sim.default_scene(seed=1, collinear=True))
    solution = solve(
        sensors, obs, SolveOptions(reference="top_lidar", estimate_offsets=False)
    )
    flagged = [e for e in quality.report(solution).edges if e.degenerate]
    assert flagged
    assert any("collinear" in msg for e in flagged for msg in e.degenerate)


def test_observation_files_round_trip(tmp_path):
    sensors, obs, _ = sim.simulate(sim.default_scene(seed=2))
    path = tmp_path / "obs.jsonl"
    observations.save(path, sensors, obs[:50])
    loaded_sensors, loaded = observations.load(path)
    assert [s.name for s in loaded_sensors] == [s.name for s in sensors]
    assert len(loaded) == 50
    np.testing.assert_allclose(loaded[0].stamp, obs[0].stamp)


def test_exports_are_written(solved, tmp_path):
    sensors, _, _, solution = solved
    paths = export.write_all(tmp_path, solution, sensors, quality.report(solution))
    data = json.loads(paths["solution"].read_text())
    assert set(data["poses"]) == {s.name for s in sensors}
    assert "transforms:" in paths["tf_yaml"].read_text()
    assert "static_transform_publisher" in paths["launch"].read_text()
    assert paths["urdf"].read_text().count("<joint") == len(sensors) - 1


def test_unconnected_sensor_is_refused():
    sensors, obs, _ = sim.simulate(sim.default_scene(seed=3))
    lonely = observations.Sensor("lonely", "lidar")
    with pytest.raises(ValueError, match="lonely"):
        solve(sensors + [lonely], obs, SolveOptions(reference="top_lidar"))
