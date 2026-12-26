"""Board observations, the one input every Constellation stage consumes.

Detectors already publish what Constellation needs, so it reads their existing
outputs instead of a new message (Constellation #7): a LiDAR observation is the
board pose ``lidar_board_detector`` fits (only its centre and normal are used, because
a LiDAR cannot resolve a square plate's in-plane rotation), and a camera observation
is the rectified ArUco corners ``aruco_locator_node`` publishes, paired with their
board-frame coordinates from the Target Definition.

Times are the sensor's own ``header.stamp`` in seconds; clock offsets are estimated
later, never assumed.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np

from . import geometry


@dataclass(frozen=True)
class Sensor:
    """A sensor in the graph."""

    name: str
    kind: str  # "lidar" or "camera"
    frame_id: str = ""
    ptp: bool = False
    camera_matrix: np.ndarray | None = (
        None  # 3x3, rectified (distortion is zero on the wire)
    )
    image_size: tuple[int, int] | None = None  # (width, height)

    def __post_init__(self):
        if self.kind not in ("lidar", "camera"):
            raise ValueError(
                f"sensor {self.name!r}: kind must be 'lidar' or 'camera', got {self.kind!r}"
            )
        if self.kind == "camera" and self.camera_matrix is None:
            raise ValueError(f"camera {self.name!r} needs a camera matrix")


@dataclass(frozen=True)
class LidarObservation:
    """A board seen by a LiDAR: centre and normal (oriented toward the sensor)."""

    sensor: str
    stamp: float
    board: str
    centre: np.ndarray
    normal: np.ndarray
    fit_residual: float = float("nan")
    # Detector-reported 3x3 covariances of the centre and the normal, in the sensor
    # frame. None when the detector gave none; the solver then uses its scalar sigmas.
    centre_cov: np.ndarray | None = None
    normal_cov: np.ndarray | None = None


@dataclass(frozen=True)
class CameraObservation:
    """A board seen by a camera: rectified corner pixels and their board-frame points."""

    sensor: str
    stamp: float
    board: str
    pixels: np.ndarray  # (N, 2)
    board_points: np.ndarray  # (N, 3), board frame
    marker_ids: tuple[int, ...] = field(default=())

    def board_pose(self, camera_matrix: np.ndarray) -> np.ndarray | None:
        """Board pose in the camera frame from the corners (IPPE for one marker, SQPnP otherwise)."""
        flags = cv2.SOLVEPNP_IPPE if len(self.pixels) == 4 else cv2.SOLVEPNP_SQPNP
        ok, rvec, tvec = cv2.solvePnP(
            self.board_points.astype(np.float64),
            self.pixels.astype(np.float64),
            camera_matrix,
            np.zeros(5),
            flags=flags,
        )
        if not ok:
            return None
        rotation, _ = cv2.Rodrigues(rvec)
        return geometry.pose(rotation, tvec.ravel())


Observation = LidarObservation | CameraObservation


def lidar_observation_from_pose(
    sensor: str,
    stamp: float,
    board: str,
    t_sensor_board: np.ndarray,
    fit_residual: float = float("nan"),
    pose_cov: np.ndarray | None = None,
) -> LidarObservation:
    """Reduce a fitted LiDAR board pose to centre and sensor-facing normal.

    ``pose_cov`` is the ROS ``PoseWithCovariance`` 6x6 ``[x, y, z, rx, ry, rz]``, with
    the rotation a small rotation about the sensor-frame axes. The normal's covariance
    follows from it: a rotation ``w`` moves the normal by ``w x n``.
    """
    centre = t_sensor_board[:3, 3].copy()
    normal = geometry.orient_toward_origin(centre, t_sensor_board[:3, 2].copy())
    centre_cov = normal_cov = None
    if pose_cov is not None:
        cov = np.asarray(pose_cov, dtype=float).reshape(6, 6)
        if np.all(np.isfinite(cov)) and np.trace(cov) > 0:
            skew = geometry.skew(normal)
            centre_cov = 0.5 * (cov[:3, :3] + cov[:3, :3].T)
            normal_cov = skew @ cov[3:, 3:] @ skew.T
            normal_cov = 0.5 * (normal_cov + normal_cov.T)
    return LidarObservation(
        sensor,
        float(stamp),
        board,
        centre,
        normal,
        float(fit_residual),
        centre_cov,
        normal_cov,
    )


# --- JSON lines -------------------------------------------------------------


def _encode(obs: Observation) -> dict:
    if isinstance(obs, LidarObservation):
        return {
            "kind": "lidar",
            "sensor": obs.sensor,
            "stamp": obs.stamp,
            "board": obs.board,
            "centre": obs.centre.tolist(),
            "normal": obs.normal.tolist(),
            "fit_residual": None if np.isnan(obs.fit_residual) else obs.fit_residual,
            "centre_cov": None if obs.centre_cov is None else obs.centre_cov.tolist(),
            "normal_cov": None if obs.normal_cov is None else obs.normal_cov.tolist(),
        }
    return {
        "kind": "camera",
        "sensor": obs.sensor,
        "stamp": obs.stamp,
        "board": obs.board,
        "pixels": obs.pixels.tolist(),
        "board_points": obs.board_points.tolist(),
        "marker_ids": list(obs.marker_ids),
    }


def _matrix(value) -> np.ndarray | None:
    return None if value is None else np.asarray(value, dtype=float).reshape(3, 3)


def _decode(data: dict) -> Observation:
    kind = data.get("kind")
    if kind == "lidar":
        residual = data.get("fit_residual")
        return LidarObservation(
            data["sensor"],
            float(data["stamp"]),
            data["board"],
            np.asarray(data["centre"], dtype=float),
            np.asarray(data["normal"], dtype=float),
            float("nan") if residual is None else float(residual),
            _matrix(data.get("centre_cov")),
            _matrix(data.get("normal_cov")),
        )
    if kind == "camera":
        return CameraObservation(
            data["sensor"],
            float(data["stamp"]),
            data["board"],
            np.asarray(data["pixels"], dtype=float),
            np.asarray(data["board_points"], dtype=float),
            tuple(int(i) for i in data.get("marker_ids", ())),
        )
    raise ValueError(f"unknown observation kind {kind!r}")


def encode_sensor(sensor: Sensor) -> dict:
    return {
        "name": sensor.name,
        "kind": sensor.kind,
        "frame_id": sensor.frame_id,
        "ptp": sensor.ptp,
        "camera_matrix": None
        if sensor.camera_matrix is None
        else np.asarray(sensor.camera_matrix).tolist(),
        "image_size": None if sensor.image_size is None else list(sensor.image_size),
    }


def decode_sensor(data: dict) -> Sensor:
    matrix = data.get("camera_matrix")
    size = data.get("image_size")
    return Sensor(
        data["name"],
        data["kind"],
        data.get("frame_id", ""),
        bool(data.get("ptp", False)),
        None if matrix is None else np.asarray(matrix, dtype=float),
        None if size is None else (int(size[0]), int(size[1])),
    )


def save(
    path: str | Path, sensors: list[Sensor], observations: list[Observation]
) -> None:
    """Write sensors and observations as JSON lines (first line: sensors)."""
    with open(path, "w") as out:
        out.write(json.dumps({"sensors": [encode_sensor(s) for s in sensors]}) + "\n")
        out.writelines(json.dumps(_encode(obs)) + "\n" for obs in observations)


def load(path: str | Path) -> tuple[list[Sensor], list[Observation]]:
    """Read a file written by :func:`save`."""
    with open(path) as src:
        header = json.loads(src.readline())
        if "sensors" not in header:
            raise ValueError(f"{path}: first line must hold the sensor list")
        sensors = [decode_sensor(s) for s in header["sensors"]]
        observations = [_decode(json.loads(line)) for line in src if line.strip()]
    return sensors, observations
