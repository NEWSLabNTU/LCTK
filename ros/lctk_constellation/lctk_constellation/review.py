"""Constellation review page and its JSON API (phase 4: #24, #25, #26).

The page answers three questions while the board is being walked:

- **Is every edge getting what it needs?** The sensor graph shows each edge's stage
  and sample count, spread meters show how much of the space and of the board's
  orientations it has covered, and hints say what to do next. Live board speed and
  incidence per sensor tell the operator to slow down or turn the board.
- **Is any stretch of data bad?** A residual timeline per edge shows where the solve
  disagrees with the data. Dragging over a range rejects it (a hand over a sensor, a
  dropped board); the solve re-runs without it, and the range can be restored.
- **Does the result look right?** Each camera's latest image with every LiDAR's board
  points projected through the solved extrinsics, and the board points of every
  LiDAR merged in the reference frame.

As in the assisted page (lidar_to_camera_solver/review_server.py) everything goes
through a facade, so the module needs no ROS and is tested with Flask's test client.
The server is unauthenticated: it binds 127.0.0.1 unless told otherwise, and the node
warns when it does not.
"""

from __future__ import annotations

import threading
from pathlib import Path
from typing import Protocol

import numpy as np

from .observations import LidarObservation, Observation

STATIC = Path(__file__).parent / "web"

# Edge stages, in the order an edge goes through them.
NONE, COLLECTING, DEGENERATE, OK = "none", "collecting", "degenerate", "ok"
MIN_EDGE_SAMPLES = 30
TARGET_POSITION_SPREAD_M = 1.0
TARGET_NORMAL_SPREAD_DEG = 20.0


def apply_rejections(
    observations: list[Observation], ranges: list[tuple[float, float]]
) -> list[Observation]:
    """Observations outside every rejected ``[start, end]`` range (stamps, seconds)."""
    if not ranges:
        return observations
    return [o for o in observations if not any(a <= o.stamp <= b for a, b in ranges)]


def live_motion(observations: list[Observation], window_s: float = 1.0) -> dict:
    """Latest board speed and incidence per LiDAR, from its most recent detections."""
    out = {}
    by_sensor: dict[str, list[LidarObservation]] = {}
    for o in observations:
        if isinstance(o, LidarObservation):
            by_sensor.setdefault(o.sensor, []).append(o)
    for name, items in by_sensor.items():
        last = items[-1]
        recent = [o for o in items if last.stamp - o.stamp <= window_s]
        speed = None
        if len(recent) >= 2 and recent[-1].stamp > recent[0].stamp:
            speed = float(
                np.linalg.norm(recent[-1].centre - recent[0].centre)
                / (recent[-1].stamp - recent[0].stamp)
            )
        rng = float(np.linalg.norm(last.centre))
        incidence = float(
            np.degrees(
                np.arccos(
                    np.clip(abs(last.normal @ last.centre) / max(rng, 1e-9), 0, 1)
                )
            )
        )
        out[name] = {
            "last_stamp": last.stamp,
            "speed_mps": speed,
            "incidence_deg": incidence,
            "range_m": rng,
        }
    return out


def edge_status(report) -> list[dict]:
    """Stage, spreads and hints for every edge of the last solve's quality report."""
    edges = []
    for e in report.edges:
        if e.samples == 0:
            stage = NONE
        elif e.samples < MIN_EDGE_SAMPLES:
            stage = COLLECTING
        elif e.degenerate:
            stage = DEGENERATE
        else:
            stage = OK
        hints = list(e.degenerate)
        if e.position_spread_m[2] < TARGET_POSITION_SPREAD_M:
            hints.append("cover more of the shared view: walk the board further")
        if e.normal_spread_deg[1] < TARGET_NORMAL_SPREAD_DEG:
            hints.append("turn and tilt the board more")
        edges.append(
            {
                "a": e.a,
                "b": e.b,
                "samples": e.samples,
                "stage": stage,
                "position_spread_m": list(e.position_spread_m),
                "normal_spread_deg": list(e.normal_spread_deg),
                "position_fill": min(
                    1.0, e.position_spread_m[2] / TARGET_POSITION_SPREAD_M
                ),
                "normal_fill": min(
                    1.0, e.normal_spread_deg[1] / TARGET_NORMAL_SPREAD_DEG
                ),
                "rms": [e.rms_a, e.rms_b],
                "hints": hints,
            }
        )
    return edges


def timeline(solution) -> dict:
    """Per-edge residual over time: for each joint sample both sensors of an edge saw,
    the worse of their residual block RMS, in units of sigma."""
    per_block = {(b.sample, b.sensor): b.rms for b in solution.blocks}
    series: dict[str, list[list[float]]] = {}
    for i, sample in enumerate(solution.samples):
        names = sorted(sample.sensors)
        for x in range(len(names)):
            for y in range(x + 1, len(names)):
                a, b = names[x], names[y]
                if (i, a) in per_block and (i, b) in per_block:
                    series.setdefault(f"{a} - {b}", []).append(
                        [
                            float(sample.time),
                            float(max(per_block[(i, a)], per_block[(i, b)])),
                        ]
                    )
    return {k: sorted(v) for k, v in series.items()}


def coverage(solution) -> dict:
    """Board positions (x, y in the reference frame) of the samples each edge shares."""
    out: dict[str, list[list[float]]] = {}
    for i, sample in enumerate(solution.samples):
        p = solution.board_poses[i][:3, 3]
        names = sorted(sample.sensors)
        for x in range(len(names)):
            for y in range(x + 1, len(names)):
                out.setdefault(f"{names[x]} - {names[y]}", []).append(
                    [float(p[0]), float(p[1])]
                )
    return out


def project_points(points_lidar, t_ref_lidar, t_ref_camera, k, size) -> np.ndarray:
    """LiDAR points in a camera's pixels through the solved extrinsics (in-view only)."""
    t_cam_lidar = np.linalg.inv(t_ref_camera) @ t_ref_lidar
    cam = points_lidar @ t_cam_lidar[:3, :3].T + t_cam_lidar[:3, 3]
    cam = cam[cam[:, 2] > 0.2]
    uv = cam @ np.asarray(k).T
    uv = uv[:, :2] / uv[:, 2:]
    w, h = size
    keep = (uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)
    return uv[keep]


class ReviewFacade(Protocol):
    def status(self) -> dict: ...
    def timeline(self) -> dict: ...
    def coverage(self) -> dict: ...
    def rejections(self) -> list[tuple[float, float]]: ...
    def reject(self, start: float, end: float) -> None: ...
    def restore(self, index: int | None) -> None: ...
    def overlay_jpeg(self, camera: str) -> bytes | None: ...
    def merged_cloud(self) -> dict: ...


def create_app(facade: ReviewFacade):
    from flask import Flask, Response, jsonify, request

    app = Flask(__name__, static_folder=None)

    @app.get("/")
    def index():
        return Response((STATIC / "index.html").read_bytes(), mimetype="text/html")

    @app.get("/review.js")
    def script():
        return Response((STATIC / "review.js").read_bytes(), mimetype="text/javascript")

    @app.get("/api/status")
    def status():
        return jsonify(facade.status())

    @app.get("/api/timeline")
    def get_timeline():
        return jsonify({"edges": facade.timeline(), "rejected": facade.rejections()})

    @app.get("/api/coverage")
    def get_coverage():
        return jsonify(facade.coverage())

    @app.post("/api/reject")
    def post_reject():
        body = request.get_json(silent=True) or {}
        try:
            start, end = float(body["start"]), float(body["end"])
        except (KeyError, TypeError, ValueError):
            return jsonify({"error": "send {start, end} in seconds"}), 400
        if not (np.isfinite(start) and np.isfinite(end)) or end <= start:
            return jsonify({"error": "end must be after start"}), 400
        facade.reject(start, end)
        return jsonify({"rejected": facade.rejections()})

    @app.post("/api/restore")
    def post_restore():
        body = request.get_json(silent=True) or {}
        index = body.get("index")
        if index is not None and (
            not isinstance(index, int) or isinstance(index, bool)
        ):
            return jsonify(
                {"error": "index must be an integer, or omitted to restore all"}
            ), 400
        if index is not None and not 0 <= index < len(facade.rejections()):
            return jsonify({"error": f"no rejected range {index}"}), 404
        facade.restore(index)
        return jsonify({"rejected": facade.rejections()})

    @app.get("/api/overlay/<camera>.jpg")
    def overlay(camera: str):
        data = facade.overlay_jpeg(camera)
        if data is None:
            return jsonify({"error": f"no image or solution yet for {camera!r}"}), 404
        return Response(
            data, mimetype="image/jpeg", headers={"Cache-Control": "no-store"}
        )

    @app.get("/api/cloud")
    def cloud():
        return jsonify(facade.merged_cloud())

    return app


class ReviewServer:
    """The page on its own thread; ``stop`` shuts it down."""

    def __init__(self, facade: ReviewFacade, host: str, port: int):
        from werkzeug.serving import make_server

        self._server = make_server(host, port, create_app(facade), threaded=True)
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._server.shutdown()
