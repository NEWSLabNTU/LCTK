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
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from vision_msgs.msg import Detection2DArray

from . import export, geometry, observations, quality
from .observations import CameraObservation, Sensor, lidar_observation_from_pose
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
        self.markers = board_points_by_marker(graph.get("boards", {}))
        self.lock = threading.Lock()
        self.observations: list = []
        self.frames: dict[str, str] = {}
        self.camera_info: dict[str, CameraInfo] = {}
        self.kinds: dict[str, str] = {}
        self.solving = False
        self.last_solution = None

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
        for camera in graph.get("cameras", []):
            name = camera["name"]
            self.kinds[name] = "camera"
            self._subs.append(
                self.create_subscription(
                    Detection2DArray,
                    camera["detections"],
                    self._camera_callback(name),
                    reliable,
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
        self.status_pub = self.create_publisher(String, "~/status", latched)
        self.tf = StaticTransformBroadcaster(self)
        self.timer = self.create_timer(
            float(graph.get("solve_period_s", 10.0)), self._maybe_solve
        )
        self.get_logger().info(
            f"Constellation: {len(graph.get('lidars', []))} lidars, {len(graph.get('cameras', []))} cameras, "
            f"{len(graph.get('boards', {}))} boards; output {self.output_dir}"
        )

    def _lidar_callback(self, name, board):
        def callback(msg):
            obs = lidar_observation(name, board, msg)
            if obs is not None:
                with self.lock:
                    self.frames.setdefault(name, msg.header.frame_id)
                    self.observations.append(obs)

        return callback

    def _camera_callback(self, name):
        def callback(msg):
            obs = camera_observations(name, msg, self.markers)
            if obs:
                with self.lock:
                    self.frames.setdefault(name, msg.header.frame_id)
                    self.observations.extend(obs)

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

    def _maybe_solve(self):
        with self.lock:
            if self.solving:
                return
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
                return
            names = {s.name for s in sensors}
            snapshot = [o for o in self.observations if o.sensor in names]
            self.solving = True
        threading.Thread(
            target=self._solve, args=(sensors, snapshot), daemon=True
        ).start()

    def _solve(self, sensors, snapshot, final: bool = False):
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
            if final:
                # Once, at the end: two more solves are too slow for the periodic loop.
                try:
                    rep.stability = quality.stability(sensors, snapshot, opts)
                except ValueError as exc:
                    self.get_logger().warn(f"stability check skipped: {exc}")
            staging = self.output_dir / ".staging"
            for path in export.write_all(staging, solution, sensors, rep).values():
                os.replace(path, self.output_dir / path.name)
            self._publish_tf(solution, sensors)
            self.last_solution = solution
            self._status(
                {
                    "state": "solved",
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
        except ValueError as exc:
            # A graph that cannot be solved yet (missing overlap, too few samples) is a
            # state to report, not a crash: the operator keeps moving the board.
            self._status(
                {"state": "waiting", "observations": len(snapshot), "reason": str(exc)}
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
        """One last solve on everything seen, after any periodic solve has finished."""
        self.timer.cancel()
        while True:
            with self.lock:
                if not self.solving:
                    self.solving = True
                    break
            time.sleep(0.1)
        with self.lock:
            sensors = self._sensors()
            names = {s.name for s in sensors}
            snapshot = [o for o in self.observations if o.sensor in names]
        if len(snapshot) >= self.min_observations and len(sensors) >= 2:
            self._solve(sensors, snapshot, final=True)
        else:
            with self.lock:
                self.solving = False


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
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
