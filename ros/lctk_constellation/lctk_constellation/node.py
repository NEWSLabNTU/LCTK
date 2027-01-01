"""ROS node: one joint solver for every sensor in a session.

It subscribes to every ``lidar_board_detector`` output (board pose per LiDAR and
marker) and every ``aruco_locator_node`` output (rectified corners per camera), plus
each camera's ``camera_info``. Observations accumulate; every ``solve_period_s`` a
joint solve runs in a background thread on a snapshot, then the result is published
as static TF (every sensor frame under the reference frame), as a JSON status on
``~/status``, and written to ``output_dir`` together with every observation seen, so
a session can be re-solved offline with ``constellation solve``.

The graph comes in as one JSON parameter, ``graph_json``, built by ``node_plan``::

    {"reference": "top_lidar" | null, "output_dir": "...", "solve_period_s": 10.0,
     "min_observations": 50,
     "boards": {"calibration_board": "/path/target.json5", ...},
     "lidars": [{"name": "top_lidar", "detections": [{"topic": "...", "board": "..."}]}],
     "cameras": [{"name": "front", "detections": "...", "camera_info": "...", "best_effort": true}]}
"""

from __future__ import annotations

import json
import os
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from lctk_interfaces.msg import BoardObservation
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, PointCloud2
from std_msgs.msg import String
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from vision_msgs.msg import Detection2DArray

from . import export, geometry, observations, quality
from .observations import CameraObservation, Sensor, lidar_observation_from_pose
from .review import ReviewServer, apply_rejections
from .solve import SolveOptions, solve


def _atomic(path: Path, write) -> None:
    """Write via a temporary sibling and rename, so a killed write never truncates ``path``."""
    tmp = path.with_name(path.name + ".tmp")
    write(tmp)
    os.replace(tmp, path)


def _stamp(header) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def _marker_id(value) -> int | None:
    try:
        if isinstance(value, str) and value.startswith("aruco_"):
            return int(value.removeprefix("aruco_"))
        return int(value)
    except (TypeError, ValueError):
        return None


def board_points_by_marker(
    target_paths: dict[str, str],
) -> dict[int, tuple[str, np.ndarray]]:
    """Marker id -> (board name, 4x3 board-frame corners) from the Target Definitions."""
    from lctk_target import load_target

    out: dict[int, tuple[str, np.ndarray]] = {}
    for board, path in target_paths.items():
        target = load_target(path)
        for marker_id, corners in target.marker_corners_by_id.items():
            if marker_id in out:
                raise ValueError(
                    f"ArUco id {marker_id} appears on boards {out[marker_id][0]!r} and {board!r}; "
                    "ids must be unique across the session's markers"
                )
            out[marker_id] = (board, np.asarray(corners, dtype=float))
    return out


def camera_observations(
    sensor: str, msg, markers: dict[int, tuple[str, np.ndarray]]
) -> list[CameraObservation]:
    """One observation per board seen in a Detection2DArray of rectified corners."""
    per_board: dict[str, tuple[list, list, list]] = {}
    for detection in msg.detections:
        if len(detection.results) < 4:
            continue
        marker_id = _marker_id(detection.id)
        if marker_id not in markers:
            continue
        board, corners = markers[marker_id]
        pixels = np.array(
            [
                (r.pose.pose.position.x, r.pose.pose.position.y)
                for r in detection.results[:4]
            ]
        )
        if not np.all(np.isfinite(pixels)):
            continue
        px, pts, ids = per_board.setdefault(board, ([], [], []))
        px.append(pixels)
        pts.append(corners)
        ids.append(marker_id)
    stamp = _stamp(msg.header)
    out = []
    for board, (px, pts, ids) in per_board.items():
        order = np.argsort(ids)
        out.append(
            CameraObservation(
                sensor,
                stamp,
                board,
                np.vstack([px[i] for i in order]),
                np.vstack([pts[i] for i in order]),
                tuple(int(ids[i]) for i in order),
            )
        )
    return out


def lidar_observation(sensor: str, board: str, msg):
    """A LiDAR observation from a ``BoardObservation``.

    Its stamp is already the mean time of the board's own points when the cloud
    carried point times, which is the instant the board was where it was fitted.
    """
    pose = msg.pose.pose
    q = np.array(
        [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
    )
    p = np.array([pose.position.x, pose.position.y, pose.position.z])
    if (
        not (np.all(np.isfinite(q)) and np.all(np.isfinite(p)))
        or np.linalg.norm(q) < 1e-12
    ):
        return None
    t = geometry.from_quaternion(q / np.linalg.norm(q), p)
    return lidar_observation_from_pose(
        sensor,
        _stamp(msg.header),
        board,
        t,
        fit_residual=float(msg.fit_rms_m),
        pose_cov=np.asarray(msg.pose.covariance, dtype=float),
    )


class ConstellationSolver(Node):
    def __init__(self):
        super().__init__("constellation_solver")
        graph = json.loads(self.declare_parameter("graph_json", "").value or "{}")
        if not graph.get("lidars") and not graph.get("cameras"):
            raise RuntimeError(
                "graph_json lists no sensors; constellation_solver is started by node_plan"
            )
        self.reference = graph.get("reference")
        self.output_dir = Path(graph.get("output_dir") or "constellation_out")
        self.min_observations = int(graph.get("min_observations", 50))
        self.solve_period_s = float(graph.get("solve_period_s", 10.0))
        self.final_after_idle_s = float(graph.get("final_after_idle_s", 10.0))
        self.markers = board_points_by_marker(graph.get("boards", {}))
        self.provenance = export.run_provenance(graph.get("session"))
        previous = export.archive_previous(self.output_dir)
        if previous is not None:
            self.get_logger().info(f"previous result moved to {previous}")
        self.lock = threading.Lock()
        # What the solves have covered, as (observations, rejection edits): the
        # periodic loop skips a solve that would see nothing new, and the final
        # solve runs once per version, when observations stop arriving (#155, #156).
        self.rejection_edits = 0
        self.solved_version: tuple[int, int] | None = None
        self.final_version: tuple[int, int] | None = None
        self.last_arrival: float | None = None
        self.last_solve_start = float("-inf")
        self.stopping = False
        self.observations: list = []
        self.frames: dict[str, str] = {}
        self.camera_info: dict[str, CameraInfo] = {}
        self.kinds: dict[str, str] = {}
        self.solving = False
        self.last_solution = None
        self.last_report = None
        self.last_status: dict = {"state": "collecting"}
        self.solve_id: int | None = None
        self.rejected: list[tuple[float, float]] = []
        self.max_speed = SolveOptions().max_speed
        # Verification inputs, kept raw and decoded only when the page asks.
        self.latest_inliers: dict[str, object] = {}
        self.latest_image: dict[str, tuple[str, object]] = {}

        reliable = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._subs = []
        for lidar in graph.get("lidars", []):
            name = lidar["name"]
            self.kinds[name] = "lidar"
            for det in lidar["detections"]:
                self._subs.append(
                    self.create_subscription(
                        BoardObservation,
                        det["topic"],
                        self._lidar_callback(name, det["board"]),
                        reliable,
                    )
                )
                if det.get("plane_inliers"):
                    self._subs.append(
                        self.create_subscription(
                            PointCloud2,
                            det["plane_inliers"],
                            self._store(self.latest_inliers, name),
                            qos_profile_sensor_data,
                        )
                    )
        for camera in graph.get("cameras", []):
            name = camera["name"]
            self.kinds[name] = "camera"
            topics = camera["detections"]
            for topic in [topics] if isinstance(topics, str) else topics:
                self._subs.append(
                    self.create_subscription(
                        Detection2DArray, topic, self._camera_callback(name), reliable
                    )
                )
            info_qos = (
                qos_profile_sensor_data if camera.get("best_effort", True) else reliable
            )
            self._subs.append(
                self.create_subscription(
                    CameraInfo,
                    camera["camera_info"],
                    self._info_callback(name),
                    info_qos,
                )
            )
            if camera.get("image"):
                compressed = camera.get("transport") == "compressed"
                self._subs.append(
                    self.create_subscription(
                        CompressedImage if compressed else Image,
                        camera["image"],
                        self._store_image(name, "compressed" if compressed else "raw"),
                        info_qos,
                    )
                )
        self.status_pub = self.create_publisher(String, "~/status", latched)
        self.tf = StaticTransformBroadcaster(self)
        # A one-second tick decides between a periodic solve, the final one and
        # nothing; the solve period itself is enforced in `_tick`.
        self.timer = self.create_timer(1.0, self._tick)
        self.review = None
        review_cfg = graph.get("review") or {}
        if review_cfg.get("port"):
            host = review_cfg.get("host", "127.0.0.1")
            self.review = ReviewServer(NodeReview(self), host, int(review_cfg["port"]))
            self.review.start()
            self.get_logger().info(f"review page on http://{host}:{review_cfg['port']}")
            if host != "127.0.0.1":
                self.get_logger().warn(
                    f"the review page is unauthenticated and bound to {host}: anyone who "
                    "can reach that address can reject data and trigger solves"
                )
        self.get_logger().info(
            f"Constellation: {len(graph.get('lidars', []))} lidars, {len(graph.get('cameras', []))} cameras, "
            f"{len(graph.get('boards', {}))} boards; output {self.output_dir}"
        )

    def _store(self, table, name):
        def callback(msg):
            table[name] = msg

        return callback

    def _store_image(self, name, kind):
        def callback(msg):
            self.latest_image[name] = (kind, msg)

        return callback

    def _lidar_callback(self, name, board):
        def callback(msg):
            obs = lidar_observation(name, board, msg)
            if obs is not None:
                with self.lock:
                    self.frames.setdefault(name, msg.header.frame_id)
                    self.observations.append(obs)
                    self.last_arrival = time.monotonic()

        return callback

    def _camera_callback(self, name):
        def callback(msg):
            obs = camera_observations(name, msg, self.markers)
            if obs:
                with self.lock:
                    self.frames.setdefault(name, msg.header.frame_id)
                    self.observations.extend(obs)
                    self.last_arrival = time.monotonic()

        return callback

    def _info_callback(self, name):
        def callback(msg):
            with self.lock:
                self.camera_info[name] = msg

        return callback

    def _sensors(self) -> list[Sensor]:
        out = []
        for name, kind in sorted(self.kinds.items()):
            if kind == "camera":
                info = self.camera_info.get(name)
                if info is None:
                    continue
                out.append(
                    Sensor(
                        name,
                        "camera",
                        self.frames.get(name, info.header.frame_id),
                        camera_matrix=np.asarray(info.k, dtype=float).reshape(3, 3),
                        image_size=(int(info.width), int(info.height)),
                    )
                )
            else:
                out.append(Sensor(name, "lidar", self.frames.get(name, name)))
        # A sensor with nothing observed yet cannot join the graph; keeping it would make
        # every solve fail on it instead of solving the sensors that are connected.
        seen = {o.sensor for o in self.observations}
        return [s for s in out if s.name in seen]

    def _missing(self, sensors) -> list[str]:
        present = {s.name for s in sensors}
        return sorted(n for n in self.kinds if n not in present)

    def _version(self) -> tuple[int, int]:
        """What a solve started now would cover. Call with the lock held."""
        return (len(self.observations), self.rejection_edits)

    def idle(self) -> bool:
        """Whether observations have stopped arriving, so a solve now is the final one."""
        with self.lock:
            return (
                self.last_arrival is not None
                and time.monotonic() - self.last_arrival >= self.final_after_idle_s
            )

    def _tick(self):
        """Once a second: a periodic solve, the final solve, or nothing.

        The final solve runs once observations have stopped arriving for
        ``final_after_idle_s`` (a recording ended, or the board left every
        sensor's view): it covers everything seen, adds the stability check, and
        says the result is final. Nothing is re-solved until new observations or a
        rejection change what a solve would see.
        """
        now = time.monotonic()
        with self.lock:
            if self.solving or self.last_arrival is None:
                return
            version = self._version()
            if version == self.final_version:
                return
            idle = now - self.last_arrival >= self.final_after_idle_s
            if not idle and (
                version == self.solved_version
                or now - self.last_solve_start < self.solve_period_s
            ):
                return
        self._maybe_solve(final=idle)

    def _maybe_solve(self, final: bool = False):
        with self.lock:
            if self.solving:
                return
            version = self._version()
            sensors = self._sensors()
            missing = self._missing(sensors)
            # Wait for the configured reference: solving against a stand-in would move
            # the TF parent from one solve to the next.
            if (
                len(self.observations) < self.min_observations
                or len(sensors) < 2
                or (self.reference and self.reference in missing)
            ):
                self._status(
                    {
                        "state": "collecting",
                        "observations": len(self.observations),
                        "sensors_without_data": missing,
                    }
                )
                if final:
                    self.final_version = version
                    self.get_logger().warn(
                        f"observations stopped arriving with too little to solve: "
                        f"{len(self.observations)} observations "
                        f"(at least {self.min_observations} needed), sensors without "
                        f"data: {missing or 'none'}"
                    )
                return
            names = {s.name for s in sensors}
            snapshot = apply_rejections(
                [o for o in self.observations if o.sensor in names], self.rejected
            )
            self.solving = True
            self.last_solve_start = time.monotonic()
        threading.Thread(
            target=self._solve,
            args=(sensors, snapshot, final, version, missing),
            daemon=True,
        ).start()

    def _solve(
        self,
        sensors,
        snapshot,
        final: bool = False,
        version: tuple[int, int] | None = None,
        missing: list[str] | None = None,
    ):
        started = time.monotonic()
        try:
            opts = SolveOptions(reference=self.reference or None)
            # Saved before solving: a recording that cannot be solved on its own (one
            # static placement, say) is still worth keeping to merge with others offline.
            self.output_dir.mkdir(parents=True, exist_ok=True)
            _atomic(
                self.output_dir / "observations.jsonl",
                lambda path: observations.save(path, sensors, snapshot),
            )
            solution = solve(sensors, snapshot, opts)
            rep = quality.report(solution)
            rep.frame_loss = quality.frame_loss(snapshot)
            if final:
                # Once, at the end: two more solves are too slow for the periodic loop.
                try:
                    rep.stability = quality.stability(sensors, snapshot, opts)
                except ValueError as exc:
                    self.get_logger().warn(f"stability check skipped: {exc}")
            run = export.run_record(
                self.provenance,
                final=final,
                observations=len(snapshot),
                rejected_spans=list(self.rejected),
                sensors_without_data=missing or [],
                options=opts,
            )
            staging = self.output_dir / ".staging"
            for path in export.write_all(
                staging, solution, sensors, rep, run=run
            ).values():
                os.replace(path, self.output_dir / path.name)
            self._publish_tf(solution, sensors)
            with self.lock:
                self.last_solution = solution
                self.last_report = rep
                self.solve_id = (self.solve_id or 0) + 1
                self.solved_version = version
                if final:
                    self.final_version = version
            verdict = export.verdict(solution, rep, sensors, run)
            self._status(
                {
                    "state": "final" if final else "solved",
                    "verdict": verdict.level,
                    "verdict_reasons": verdict.reasons,
                    "observations": len(snapshot),
                    "samples": len(solution.samples),
                    "seconds": round(time.monotonic() - started, 2),
                    "reference": solution.reference,
                    "offsets_ms": {
                        n: round(v * 1000, 2) for n, v in solution.offsets.items()
                    },
                    "sigma_rotation_deg": solution.sigma_rotation_deg,
                    "sigma_translation_m": solution.sigma_translation_m,
                    "edges": [
                        {
                            "a": e.a,
                            "b": e.b,
                            "samples": e.samples,
                            "degenerate": e.degenerate,
                        }
                        for e in rep.edges
                    ],
                }
            )
            if final:
                advice = (
                    ""
                    if self.stopping
                    else " Stop the run now (Ctrl+C), or keep moving the board to refine it."
                )
                self.get_logger().info(
                    f"FINAL result ({verdict.level}) over {len(snapshot)} observations, "
                    f"{len(solution.samples)} samples, written to {self.output_dir}."
                    + advice
                )
                for reason in verdict.reasons:
                    self.get_logger().info(f"  - {reason}")
        except ValueError as exc:
            # A graph that cannot be solved yet (missing overlap, too few samples) is a
            # state to report, not a crash: the operator keeps moving the board.
            with self.lock:
                if final:
                    self.final_version = version
            self._status(
                {"state": "waiting", "observations": len(snapshot), "reason": str(exc)}
            )
            if final:
                self.get_logger().error(
                    f"final solve over {len(snapshot)} observations failed: {exc}"
                )
        finally:
            with self.lock:
                self.solving = False

    def _publish_tf(self, solution, sensors):
        if not rclpy.ok():
            return  # shutting down: the files are written, there is no graph to tell
        stamp = self.get_clock().now().to_msg()
        msgs = []
        for e in export.tf_entries(solution, sensors):
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = e["parent"]
            t.child_frame_id = e["child"]
            (
                t.transform.translation.x,
                t.transform.translation.y,
                t.transform.translation.z,
            ) = e["translation"]
            (
                t.transform.rotation.x,
                t.transform.rotation.y,
                t.transform.rotation.z,
                t.transform.rotation.w,
            ) = e["rotation_xyzw"]
            msgs.append(t)
        if msgs:
            self.tf.sendTransform(msgs)

    def _status(self, data: dict):
        self.last_status = data
        if not rclpy.ok():
            return
        self.status_pub.publish(String(data=json.dumps(data)))
        if data.get("state") == "solved":
            self.get_logger().info(
                f"solved {data['samples']} samples in {data['seconds']} s; offsets ms {data['offsets_ms']}"
            )
        elif data.get("state") == "waiting":
            self.get_logger().warn(
                f"not solvable yet: {data['reason']}", throttle_duration_sec=30.0
            )

    def final_solve(self):
        """The final solve on shutdown, unless the idle-time one already covers everything.

        A run that ends while observations are still arriving (a live rig stopped
        mid-walk) has no final result yet; this makes one. `node_plan` gives the node
        a shutdown budget long enough for it (#155).
        """
        self.timer.cancel()
        self.stopping = True
        while True:
            with self.lock:
                if not self.solving:
                    self.solving = True
                    break
            time.sleep(0.1)
        with self.lock:
            version = self._version()
            if version == self.final_version:
                self.solving = False
                self.get_logger().info(
                    f"final result already written to {self.output_dir}"
                )
                return
            sensors = self._sensors()
            missing = self._missing(sensors)
            names = {s.name for s in sensors}
            snapshot = apply_rejections(
                [o for o in self.observations if o.sensor in names], self.rejected
            )
        if len(snapshot) >= self.min_observations and len(sensors) >= 2:
            self.get_logger().info(
                f"shutting down: final solve over {len(snapshot)} observations; "
                "this takes about as long as the last solve, wait for it"
            )
            self._solve(sensors, snapshot, True, version, missing)
        else:
            with self.lock:
                self.solving = False


class NodeReview:
    """The review page's view of the node; every read takes the node's lock."""

    def __init__(self, node: ConstellationSolver):
        self.node = node

    def status(self) -> dict:
        from . import review

        n = self.node
        with n.lock:
            observations = list(n.observations[-3000:])
            counts: dict[str, int] = {}
            for o in n.observations:
                counts[o.sensor] = counts.get(o.sensor, 0) + 1
            solution, report = n.last_solution, n.last_report
            base = dict(n.last_status)
            solve_id = n.solve_id
        weak = {} if solution is None else export.weak_offsets(solution)
        sensors = []
        for name, kind in sorted(n.kinds.items()):
            entry = {"name": name, "kind": kind, "observations": counts.get(name, 0)}
            if solution is not None and name in solution.poses:
                entry["offset_ms"] = 1000 * solution.offsets.get(name, 0.0)
                entry["sigma_rotation_deg"] = solution.sigma_rotation_deg.get(name, 0.0)
                entry["sigma_translation_m"] = solution.sigma_translation_m.get(
                    name, 0.0
                )
                entry["sigma_offset_ms"] = 1000 * solution.sigma_offset_s.get(name, 0.0)
                entry["offset_weak"] = name in weak
            sensors.append(entry)
        return {
            **base,
            "observations": sum(counts.values()),
            "reference": solution.reference if solution is not None else n.reference,
            "sensors": sensors,
            "edges": review.edge_status(report) if report is not None else [],
            "live": review.live_motion(observations),
            "max_speed": n.max_speed,
            "solve_id": solve_id,
            "rejected": list(n.rejected),
        }

    def timeline(self) -> dict:
        from . import review

        solution = self.node.last_solution
        return {} if solution is None else review.timeline(solution)

    def coverage(self) -> dict:
        from . import review

        solution = self.node.last_solution
        return {} if solution is None else review.coverage(solution)

    def rejections(self) -> list:
        with self.node.lock:
            return list(self.node.rejected)

    def reject(self, start: float, end: float) -> None:
        with self.node.lock:
            self.node.rejected.append((start, end))
            self.node.rejection_edits += 1
        self.node._maybe_solve(final=self.node.idle())

    def restore(self, index: int | None) -> None:
        with self.node.lock:
            if index is None:
                self.node.rejected.clear()
            else:
                self.node.rejected.pop(index)
            self.node.rejection_edits += 1
        self.node._maybe_solve(final=self.node.idle())

    def _points(self, msg) -> np.ndarray:
        from sensor_msgs_py import point_cloud2

        pts = point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
        return np.stack([pts["x"], pts["y"], pts["z"]], axis=1).astype(float)

    def _image(self, camera: str):
        import cv2

        kind, msg = self.node.latest_image.get(camera, (None, None))
        if msg is None:
            return None
        if kind == "compressed":
            return cv2.imdecode(
                np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR
            )
        channels = {"bgr8": 3, "rgb8": 3, "mono8": 1}.get(msg.encoding)
        if channels is None:
            return None
        img = np.frombuffer(bytes(msg.data), np.uint8).reshape(
            msg.height, msg.width, channels
        )
        if msg.encoding == "rgb8":
            return img[..., ::-1].copy()
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR) if channels == 1 else img.copy()

    def overlay_jpeg(self, camera: str) -> bytes | None:
        import cv2

        from . import review

        n = self.node
        solution = n.last_solution
        info = n.camera_info.get(camera)
        image = self._image(camera)
        if (
            solution is None
            or info is None
            or image is None
            or camera not in solution.poses
        ):
            return None
        k = np.asarray(info.k, dtype=float).reshape(3, 3)
        # BGR: blue, orange, green, purple; distinct for each LiDAR.
        colours = [(194, 109, 47), (45, 85, 194), (87, 139, 46), (181, 79, 138)]
        for i, (lidar, msg) in enumerate(sorted(n.latest_inliers.items())):
            if lidar not in solution.poses:
                continue
            uv = review.project_points(
                self._points(msg),
                solution.poses[lidar],
                solution.poses[camera],
                k,
                (image.shape[1], image.shape[0]),
            )
            colour = colours[i % len(colours)]
            for u, v in uv.astype(int):
                cv2.circle(image, (int(u), int(v)), 1, colour, -1)
            cv2.putText(
                image,
                lidar,
                (10, 25 + 22 * i),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                colour,
                2,
            )
        ok, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 80])
        return jpeg.tobytes() if ok else None

    def merged_cloud(self) -> dict:
        n = self.node
        solution = n.last_solution
        if solution is None:
            return {}
        out = {}
        for lidar, msg in sorted(n.latest_inliers.items()):
            if lidar not in solution.poses:
                continue
            pts = self._points(msg)
            if len(pts) > 600:
                pts = pts[:: len(pts) // 600]
            t = solution.poses[lidar]
            ref = pts @ t[:3, :3].T + t[:3, 3]
            out[lidar] = ref[:, :2].tolist()
        return out


def main(args=None):
    rclpy.init(args=args)
    node = ConstellationSolver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl-C, or launch shutting the context down on SIGINT: both end the run.
        pass
    finally:
        node.final_solve()
        if node.review is not None:
            node.review.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
