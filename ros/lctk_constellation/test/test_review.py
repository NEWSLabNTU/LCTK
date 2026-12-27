"""Constellation review page (phase 4): API through a fake facade, and the helpers
on simulated solves (#24, #25, #26)."""

import numpy as np
import pytest
from lctk_constellation import geometry, quality, review, sim
from lctk_constellation.observations import LidarObservation
from lctk_constellation.solve import SolveOptions, solve

flask = pytest.importorskip("flask")


class FakeFacade:
    def __init__(self):
        self.ranges = []

    def status(self):
        return {
            "state": "solved",
            "sensors": [],
            "edges": [],
            "live": {},
            "solve_id": 1,
        }

    def timeline(self):
        return {"a - b": [[1.0, 0.5]]}

    def coverage(self):
        return {"a - b": [[5.0, 0.0]]}

    def rejections(self):
        return list(self.ranges)

    def reject(self, start, end):
        self.ranges.append((start, end))

    def restore(self, index):
        if index is None:
            self.ranges.clear()
        else:
            self.ranges.pop(index)

    def overlay_jpeg(self, camera):
        return b"\xff\xd8jpeg" if camera == "cam" else None

    def merged_cloud(self):
        return {"l": [[1.0, 2.0]]}


@pytest.fixture
def client():
    facade = FakeFacade()
    return review.create_app(facade).test_client(), facade


def test_page_and_status_are_served(client):
    c, _ = client
    assert b"Constellation review" in c.get("/").data
    assert c.get("/review.js").status_code == 200
    assert c.get("/api/status").get_json()["state"] == "solved"


def test_reject_and_restore_ranges(client):
    c, facade = client
    assert c.post("/api/reject", json={"start": 10.0, "end": 12.0}).status_code == 200
    assert facade.ranges == [(10.0, 12.0)]
    assert c.post("/api/reject", json={"start": 5.0, "end": 4.0}).status_code == 400
    assert c.post("/api/restore", json={"index": 3}).status_code == 404
    assert c.post("/api/restore", json={"index": 0}).status_code == 200
    assert facade.ranges == []


def test_overlay_and_cloud(client):
    c, _ = client
    assert c.get("/api/overlay/cam.jpg").mimetype == "image/jpeg"
    assert c.get("/api/overlay/other.jpg").status_code == 404
    assert c.get("/api/cloud").get_json() == {"l": [[1.0, 2.0]]}


def _corrupt(observations, sensor, start, end, shift):
    out = []
    for o in observations:
        if o.sensor == sensor and start <= o.stamp <= end:
            o = LidarObservation(
                o.sensor,
                o.stamp,
                o.board,
                o.centre + shift,
                o.normal,
                o.fit_residual,
                o.centre_cov,
                o.normal_cov,
            )
        out.append(o)
    return out


def test_rejecting_an_injected_bad_range_restores_accuracy():
    """#25 / #23: 30 s of a LiDAR's detections displaced by 8 cm (the sensor knocked
    and knocked back, a wrong cluster tracked for a while) spoil the solve beyond what
    the robust loss absorbs; rejecting that range restores it."""
    sensors, obs, truth = sim.simulate(sim.default_scene(seed=4))
    stamps = sorted(o.stamp for o in obs if o.sensor == "front_lidar")
    start = stamps[len(stamps) // 4]
    end = start + 30.0
    bad = _corrupt(obs, "front_lidar", start, end, np.array([0.0, 0.08, 0.0]))
    opts = SolveOptions(reference="top_lidar", estimate_offsets=False)
    rel = truth.relative("top_lidar")

    def error(observations):
        s = solve(sensors, observations, opts)
        return geometry.translation_error(s.poses["front_lidar"], rel["front_lidar"]), s

    spoiled, solution = error(bad)
    restored, _ = error(review.apply_rejections(bad, [(start, end)]))
    assert spoiled > 0.012
    assert restored < 0.005
    # And the timeline shows where: residuals inside the range stand out. Less than
    # under a fixed noise model: each LiDAR's noise is measured from the spoiled solve
    # (#152), and the displacement lands on one in-plane axis, whose measured sigma it
    # raises. About 1.4x remains.
    series = review.timeline(solution)
    inside = [
        v
        for k, pts in series.items()
        if "front_lidar" in k
        for t, v in pts
        if start <= t <= end
    ]
    outside = [
        v
        for k, pts in series.items()
        if "front_lidar" in k
        for t, v in pts
        if not start <= t <= end
    ]
    assert np.median(inside) > 1.3 * np.median(outside)


def test_edge_status_and_live_motion():
    sensors, obs, _ = sim.simulate(sim.default_scene(seed=1, collinear=True))
    solution = solve(
        sensors, obs, SolveOptions(reference="top_lidar", estimate_offsets=False)
    )
    edges = review.edge_status(quality.report(solution))
    assert any(e["stage"] == review.DEGENERATE for e in edges)
    live = review.live_motion(obs)
    assert set(live) == {"top_lidar", "front_lidar"}
    assert all(
        v["speed_mps"] is not None and v["speed_mps"] < 2.0 for v in live.values()
    )


def test_projection_keeps_in_view_points():
    t_ref_cam = sim.camera_pose([0.0, 0.0, 0.0], 0.0)
    pts = np.array([[5.0, 0.0, 0.0], [-5.0, 0.0, 0.0]])  # ahead, behind
    uv = review.project_points(pts, np.eye(4), t_ref_cam, sim.intrinsics(), (1280, 720))
    assert len(uv) == 1
    np.testing.assert_allclose(uv[0], [640, 360], atol=1e-6)
