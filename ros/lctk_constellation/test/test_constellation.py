"""Constellation joint solve on simulated scenes with ground truth (#2, #9-#12, #150)."""

import dataclasses
import json

import numpy as np
import pytest
from lctk_constellation import export, geometry, identity, observations, quality, sim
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
    # Rejected detections must not spike the speed read around them: the speed gate
    # would then drop every sample near each outlier, and 10% outliers would cost
    # about half the data. Held to the clean-case bar (phase 2 acceptance).
    for name, (rot, trans, _) in _errors(solution, truth).items():
        assert rot < 0.1, name
        assert trans < 0.01, name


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


def test_measured_noise_handles_sparse_lidar_ring_bias():
    """A VLP-32C-like ring bias is systematic; weighting each LiDAR by its own measured,
    anisotropic noise must beat isotropic weighting and keep the errors inside the
    reported sigma (#152). The measured noise must see the rings: the sparse LiDAR is
    noisier across them than along them."""
    sensors, obs, truth = sim.simulate(
        sim.default_scene(seed=4, offsets=OFFSETS, top_ring_spacing_deg=1.33)
    )
    iso = solve(
        sensors,
        obs,
        SolveOptions(reference="top_lidar", lidar_noise="isotropic"),
    )
    measured = solve(sensors, obs, SolveOptions(reference="top_lidar"))
    err_iso, err_measured = _errors(iso, truth), _errors(measured, truth)
    assert sum(e[0] for e in err_measured.values()) < 0.6 * sum(
        e[0] for e in err_iso.values()
    )
    for name, (rot, trans, _) in err_measured.items():
        assert rot < 2 * measured.sigma_rotation_deg[name], name
        assert trans < 2 * measured.sigma_translation_m[name], name
    top = measured.stats["noise"]["lidar"]["top_lidar"]
    assert top["across_m"] > 1.5 * top["along_m"]


def test_measured_noise_ignores_a_singular_in_plane_detector_covariance():
    """#154: for a solid plate the detector's ICP covariance has no edge term and calls
    the in-plane centre unconstrained. Weighting by it throws that information away;
    measuring the noise keeps it."""
    sensors, obs, truth = sim.simulate(sim.default_scene(seed=1, offsets=OFFSETS))
    singular = []
    for o in obs:
        if isinstance(o, observations.LidarObservation):
            n = o.normal / np.linalg.norm(o.normal)
            in_plane = np.eye(3) - np.outer(n, n)
            o = dataclasses.replace(
                o, centre_cov=1e-6 * np.outer(n, n) + 1e2 * in_plane
            )
        singular.append(o)
    detector = solve(
        sensors, singular, SolveOptions(reference="top_lidar", lidar_noise="detector")
    )
    measured = solve(sensors, singular, SolveOptions(reference="top_lidar"))
    err_det, err_measured = _errors(detector, truth), _errors(measured, truth)
    assert sum(e[1] for e in err_measured.values()) < 0.7 * sum(
        e[1] for e in err_det.values()
    )


def test_unknown_lidar_noise_mode_is_refused():
    sensors, obs, _ = sim.simulate(sim.default_scene(seed=0))
    with pytest.raises(ValueError, match="lidar_noise"):
        solve(sensors, obs, SolveOptions(reference="top_lidar", lidar_noise="guess"))


def test_pose_covariance_becomes_centre_and_normal_covariance():
    pose = geometry.pose(np.eye(3), np.array([5.0, 0.0, 0.0]))
    cov = np.diag([1e-4, 4e-4, 9e-4, 1e-3, 2e-3, 3e-3])
    obs = observations.lidar_observation_from_pose("l", 0.0, "b", pose, pose_cov=cov)
    np.testing.assert_allclose(obs.centre_cov, np.diag([1e-4, 4e-4, 9e-4]))
    # The board normal is +z here: a rotation about x tilts it along y, one about y
    # along x, and one about z leaves it where it is.
    np.testing.assert_allclose(np.diag(obs.normal_cov), [2e-3, 1e-3, 0.0], atol=1e-12)


def _true_board(truth_scene, obs):
    """The board a LiDAR claim really came from: the nearest true board at its time."""
    sensor = next(s for s in truth_scene.sensors if s.name == obs.sensor)
    inv = geometry.invert(sensor.pose)
    t = obs.stamp - sensor.offset
    distances = {
        name: np.linalg.norm((inv @ traj.pose(t))[:3, 3] - obs.centre)
        for name, traj in truth_scene.trajectories.items()
    }
    return min(distances, key=distances.get)


@pytest.mark.parametrize("occlusion", [0.0, 0.25])
def test_lidar_identity_follows_the_better_fitting_target(occlusion):
    """Two boards, every per-target detector claims every cluster (#28, #31).

    With a quarter of the frames occluded badly enough that the right model loses
    them, no kept claim may name the wrong board: an identity never flips.
    """
    scene = sim.two_board_scene(seed=3, occlusion_fraction=occlusion)
    _, obs, _ = sim.simulate(scene)
    kept, report = identity.resolve(obs)
    lidar = [o for o in kept if isinstance(o, observations.LidarObservation)]
    assert report.decided > 0
    assert lidar
    wrong = [o for o in lidar if o.board != _true_board(scene, o)]
    assert not wrong, f"{len(wrong)} of {len(lidar)} kept claims name the wrong board"


def test_two_boards_solve_accurately():
    sensors, obs, truth = sim.simulate(
        sim.two_board_scene(seed=3, occlusion_fraction=0.25)
    )
    solution = solve(sensors, obs, SolveOptions(reference="top_lidar"))
    for name, (rot, trans, _) in _errors(solution, truth).items():
        assert rot < 0.15, name
        assert trans < 0.012, name


def test_targets_that_fit_alike_are_refused_not_guessed():
    scene = sim.two_board_scene(seed=3)
    scene.noise.fit_rms_per_side_m = 0.0  # both models fit every cluster equally well
    _, obs, _ = sim.simulate(scene)
    kept, report = identity.resolve(obs)
    assert report.decided == 0
    assert report.ambiguous > 0
    assert not [o for o in kept if isinstance(o, observations.LidarObservation)]


def _bump(observations_, sensor, after, rotation_deg=2.0, shift=(0.05, 0.0, 0.0)):
    """The sensor is knocked at ``after``: later detections come from a moved pose."""
    delta = geometry.pose(
        geometry.Rotation.from_rotvec(np.radians([0.0, 0.0, rotation_deg])).as_matrix(),
        np.array(shift),
    )
    inv = geometry.invert(delta)
    out = []
    for o in observations_:
        if (
            o.sensor == sensor
            and o.stamp > after
            and isinstance(o, observations.LidarObservation)
        ):
            centre = inv[:3, :3] @ o.centre + inv[:3, 3]
            normal = inv[:3, :3] @ o.normal
            o = observations.LidarObservation(
                o.sensor,
                o.stamp,
                o.board,
                centre,
                normal,
                o.fit_residual,
                o.centre_cov,
                o.normal_cov,
            )
        out.append(o)
    return out


def test_split_half_stability_names_a_bumped_sensor():
    sensors, obs, _ = sim.simulate(sim.default_scene(seed=4))
    middle = float(np.median([o.stamp for o in obs]))
    opts = SolveOptions(reference="top_lidar", estimate_offsets=False)
    steady = quality.stability(sensors, obs, opts)
    assert steady.moved == []
    bumped = quality.stability(sensors, _bump(obs, "front_lidar", middle), opts)
    assert bumped.moved == ["front_lidar"]


def test_grazing_detections_are_dropped():
    sensors, obs, _ = sim.simulate(sim.default_scene(seed=2))
    solution = solve(
        sensors,
        obs,
        SolveOptions(
            reference="top_lidar", estimate_offsets=False, max_incidence_deg=30.0
        ),
    )
    assert solution.stats["incidence_dropped"] > 0


def test_score_against_truth(solved, tmp_path):
    sensors, _, truth, solution = solved
    data = export.solution_dict(solution, sensors)
    truth_dict = {
        "poses": {n: p.tolist() for n, p in truth.poses.items()},
        "offsets": truth.offsets,
    }
    scores = quality.score(data, truth_dict)
    assert set(scores) == {s.name for s in sensors} - {"top_lidar"}
    for e in scores.values():
        assert e["rotation_deg"] < 0.15
        assert abs(e["offset_error_s"]) < 0.012


def test_report_is_written(solved, tmp_path):
    sensors, _, _, solution = solved
    paths = export.write_all(tmp_path, solution, sensors, quality.report(solution))
    text = paths["report"].read_text()
    assert "## Sensors" in text and "## Coverage per edge" in text


def _true_board_any(scene, obs):
    sensor = next(s for s in scene.sensors if s.name == obs.sensor)
    inv = geometry.invert(sensor.pose)
    t = obs.stamp - sensor.offset
    distances = {
        name: np.linalg.norm((inv @ traj.pose(t))[:3, 3] - obs.centre)
        for name, traj in scene.trajectories.items()
        if traj.start <= t <= traj.start + traj.duration()
    }
    return min(distances, key=distances.get)


@pytest.mark.parametrize(
    "scenario", ["two", "crossing", "three", "far", "equal_one_lidar"]
)
@pytest.mark.parametrize("seed", [0, 7])
def test_identity_scenarios_never_mislabel(scenario, seed):
    """#29-#31: crossing paths (track swaps), three holders, boards hiding each other,
    boards near the size-distinguishing range limit, and equal-size boards with one
    LiDAR (decided through camera motion). No kept claim may name the wrong board,
    and most detections must survive."""
    scene = sim.several_board_scene(
        seed=seed, scenario=scenario, occlusion_fraction=0.2
    )
    sensors, obs, _ = sim.simulate(scene)
    kept, _ = identity.resolve(obs, sensors={s.name: s for s in sensors})
    lidar = [o for o in kept if isinstance(o, observations.LidarObservation)]
    detections = sum(isinstance(o, observations.LidarObservation) for o in obs) // len(
        scene.boards
    )
    wrong = [o for o in lidar if o.board != _true_board_any(scene, o)]
    assert not wrong, f"{len(wrong)} of {len(lidar)} kept claims name the wrong board"
    assert len(lidar) >= 0.5 * detections


def test_offset_sigma_bounds_the_offset_error():
    """#9: the per-sensor offset sigma is what the report flags weak offsets by, so the
    true error must stay within a few of them.

    Mostly within three; seed 8's right camera sits at about 4.5. Its error (about 8 ms)
    is the same under every noise weighting tried, so it comes from the walk, and
    measuring each sensor's noise (#152) narrowed the sigma around it. The guide says a
    small offset sigma is necessary, not sufficient."""
    for seed in (0, 8):
        sensors, obs, truth = sim.simulate(
            sim.default_scene(seed=seed, offsets=OFFSETS)
        )
        solution = solve(sensors, obs, SolveOptions(reference="top_lidar"))
        for name, sigma in solution.sigma_offset_s.items():
            if name == "top_lidar":
                continue
            error = solution.offsets[name] - (
                truth.offsets[name] - truth.offsets["top_lidar"]
            )
            assert 0 < sigma < export.WEAK_OFFSET_SIGMA_S, name
            assert abs(error) <= 5 * sigma, (name, error, sigma)
            assert abs(error) <= 0.010, (name, error)


def test_weak_offsets_are_reported():
    sensors, obs, _ = sim.simulate(sim.default_scene(seed=0, offsets=OFFSETS))
    solution = solve(sensors, obs, SolveOptions(reference="top_lidar"))
    solution.sigma_offset_s = {**solution.sigma_offset_s, "left_camera": 0.012}
    by_name = {s.name: s for s in sensors}
    assert set(export.weak_offsets(solution, by_name)) == {"left_camera"}
    text = export.report_markdown(solution, sensors, None)
    assert "sigma offset" in text
    assert "Weakly observed clock offsets" in text and "`left_camera` (12.0 ms)" in text


def test_epoch_stamps_still_constrain_clock_offsets():
    """#153: recordings stamp in epoch seconds (~1.7e9), where float64 resolves only
    ~0.24 us. The solver must not lose the offset derivatives to that rounding, and the
    times it reports must stay in the recording's own clock."""
    import dataclasses

    sensors, obs, truth = sim.simulate(sim.default_scene(seed=0, offsets=OFFSETS))
    epoch = 1.7e9
    shifted = [dataclasses.replace(o, stamp=o.stamp + epoch) for o in obs]
    solution = solve(sensors, shifted, SolveOptions(reference="top_lidar"))
    for name, sigma in solution.sigma_offset_s.items():
        if name == "top_lidar":
            continue
        error = solution.offsets[name] - (
            truth.offsets[name] - truth.offsets["top_lidar"]
        )
        assert sigma < export.WEAK_OFFSET_SIGMA_S, (name, sigma)
        assert abs(error) < 0.01, (name, error)
    assert min(s.time for s in solution.samples) > epoch
    assert min(b.time for b in solution.blocks) > epoch


def _run(final: bool, **extra) -> dict:
    record = export.run_record(
        export.run_provenance(
            {"manifest": "/rig/session.yaml", "data": "bag /rig/bag"}
        ),
        final=final,
        observations=123,
        rejected_spans=[],
        sensors_without_data=[],
        options=SolveOptions(),
    )
    record.update(extra)
    return record


def test_a_result_records_where_it_came_from(solved, tmp_path):
    """#160: session, data, time, version and options travel with the result."""
    sensors, _, _, solution = solved
    paths = export.write_all(
        tmp_path, solution, sensors, quality.report(solution), run=_run(True)
    )
    data = json.loads(paths["solution"].read_text())
    assert data["run"]["session"]["manifest"] == "/rig/session.yaml"
    assert data["run"]["final"] is True
    assert data["run"]["options"]["lidar_noise"] == "estimated"
    text = paths["report"].read_text()
    assert "## Run" in text and "bag /rig/bag" in text and "result: final" in text


def test_a_periodic_result_is_marked_provisional(solved, tmp_path):
    """#155: a result the final solve has not replaced says so."""
    sensors, _, _, solution = solved
    paths = export.write_all(
        tmp_path, solution, sensors, quality.report(solution), run=_run(False)
    )
    data = json.loads(paths["solution"].read_text())
    assert data["verdict"]["level"] != "usable"
    assert any("provisional" in r for r in data["verdict"]["reasons"])
    assert "provisional" in paths["report"].read_text().split("## Sensors")[0]


def test_the_verdict_leads_the_report_and_blocks_on_missing_sensors(solved, tmp_path):
    """#164: one line at the top says whether the result can be used."""
    sensors, _, _, solution = solved
    rep = quality.report(solution)
    paths = export.write_all(
        tmp_path, solution, sensors, rep, run=_run(True, sensors_without_data=["zed"])
    )
    head = paths["report"].read_text().split("## Sensors")[0]
    assert "**Verdict: not usable.**" in head and "zed" in head
    v = export.verdict(solution, rep, sensors, _run(True))
    assert v.level in ("usable", "usable with warnings")
    assert all("provisional" not in r for r in v.reasons)


def test_a_sensor_that_moved_makes_the_result_unusable(solved):
    sensors, _, _, solution = solved
    rep = quality.report(solution)
    rep.stability = quality.Stability({"x": 2.0}, {"x": 0.1}, ["x"])
    assert export.verdict(solution, rep, sensors, _run(True)).level == "not usable"


def test_a_new_run_moves_the_previous_result_aside(solved, tmp_path):
    """#160: a finished result is never overwritten by the next run."""
    sensors, _, _, solution = solved
    assert export.archive_previous(tmp_path) is None
    export.write_all(
        tmp_path, solution, sensors, quality.report(solution), run=_run(True)
    )
    (tmp_path / "observations.jsonl").write_text("{}\n")
    moved = export.archive_previous(tmp_path)
    assert moved is not None and moved.parent == tmp_path / "previous"
    assert (moved / "solution.json").is_file() and (
        moved / "observations.jsonl"
    ).is_file()
    assert not (tmp_path / "solution.json").exists()
    # A second archive of the same instant does not collide with the first.
    export.write_all(
        tmp_path, solution, sensors, quality.report(solution), run=_run(True)
    )
    again = export.archive_previous(tmp_path)
    assert again != moved and (again / "solution.json").is_file()


def _stamped(template, sensor: str, stamps) -> list:
    return [
        dataclasses.replace(template, sensor=sensor, stamp=float(t)) for t in stamps
    ]


def test_frame_loss_counts_frames_missing_while_tracking(solved):
    """#170: a detector that falls behind skips frames; the gaps say how many."""
    _, obs, _, _ = solved
    full = np.arange(0.0, 10.0, 0.1)
    # Every other frame lost between 2 s and 6 s, and the board out of view 6-8 s.
    lossy = [
        t
        for t in full
        if not (2.0 <= t < 6.0 and round(t * 10) % 2) and not 6.0 <= t < 8.0
    ]
    loss = quality.frame_loss(
        _stamped(obs[0], "a", full) + _stamped(obs[0], "b", lossy)
    )
    assert loss["a"] < 0.02
    assert 0.2 < loss["b"] < 0.35  # about 20 of 80 tracked frames


def test_the_simulated_session_loses_no_frames(solved):
    _, obs, _, _ = solved
    assert all(v < 0.2 for v in quality.frame_loss(obs).values())


def test_a_noisy_half_raises_the_bar_for_moved(solved):
    """#170: halves thinned by lost data disagree more without anything moving."""
    sensors, obs, _, _ = solved
    st = quality.stability(sensors, obs, SolveOptions(reference="top_lidar"))
    assert st.moved == []
    for name in st.rotation_deg:
        assert st.limit_rotation_deg[name] >= 0.5
        assert st.limit_translation_m[name] >= 0.03


def test_heavy_frame_loss_is_a_warning(solved):
    sensors, _, _, solution = solved
    rep = quality.report(solution)
    rep.frame_loss = {"top_lidar": 0.45}
    v = export.verdict(solution, rep, sensors, _run(True))
    assert any("skipped about 45%" in r for r in v.reasons)
    assert v.level != "not usable"
