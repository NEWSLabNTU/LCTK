"""Observation-level simulator with ground truth (Constellation #2).

A scene is a rig of LiDARs and cameras, one or more square boards, and a holder
trajectory per board. The simulator samples each sensor at its own rate on its own
clock (``stamp = true time + offset``), applies visibility (range, field of view,
incidence, front face only; the holder stands behind the board, so a sensor behind the
board plane sees nothing), and adds noise. It returns the observations Constellation
consumes plus the ground truth they came from.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from . import geometry
from .observations import CameraObservation, LidarObservation, Observation, Sensor


@dataclass
class SimSensor:
    name: str
    kind: str
    pose: np.ndarray  # sensor in the world (rig) frame
    rate: float
    offset: float = 0.0
    ptp: bool = False
    fov_h_deg: float = 360.0
    fov_v_deg: float = 40.0
    max_range: float = 25.0
    camera_matrix: np.ndarray | None = None
    image_size: tuple[int, int] = (1280, 720)
    # Vertical spacing of a spinning LiDAR's rings; 0 for a dense (solid-state) sensor.
    ring_spacing_deg: float = 0.0


@dataclass
class SimBoard:
    name: str
    side: float
    marker_side: float

    def marker_points(self) -> np.ndarray:
        h = self.marker_side / 2
        return np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]])


@dataclass
class Noise:
    lidar_centre: float = 0.01
    lidar_centre_per_m: float = 0.002
    lidar_normal: float = 0.01
    pixel: float = 0.5
    outlier_fraction: float = 0.0
    outlier_kinds: tuple[str, ...] = ("lidar", "camera")  # which sensors get outliers
    max_incidence_deg: float = 60.0
    # Ring quantisation: a sparse LiDAR's centre estimate is biased across its rings by
    # up to +-ring_bias of one ring gap, depending on where the rings cross the board.
    # The bias is a smooth function of elevation, so it is systematic, not white.
    ring_bias: float = 0.5
    # Report a covariance with each LiDAR detection, as lidar_board_detector does.
    report_covariance: bool = True
    # Per-target detectors: every target's detector claims every visible board, with a
    # fit RMS that grows with the size mismatch. Occlusion spikes the right fit.
    claim_all_targets: bool = False
    fit_rms: float = 0.02
    fit_rms_per_side_m: float = 0.25
    occlusion_fraction: float = 0.0
    occlusion_factor: float = 6.0  # enough to make the right model lose that frame
    # Beyond this range the size mismatch no longer shows in the fit (the LiDAR's
    # sampling is too coarse): the mismatch term fades to zero at it.
    distinguish_range_m: float = float("inf")
    # Boards hide each other: a board behind another holder's board is not seen.
    board_occlusion: bool = True


@dataclass
class Trajectory:
    """Holder path: waypoints walked at ``speed``, height and pan/tilt oscillations."""

    waypoints: np.ndarray  # (K, 2) ground positions
    speed: float = 0.25
    height: float = 1.4
    height_amplitude: float = 0.3
    pan_amplitude_deg: float = 30.0
    tilt_amplitude_deg: float = 20.0
    face_toward: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 1.2]))
    start: float = 0.0
    speed_variation: float = 0.8
    speed_period: float = 8.0

    def _arc(self):
        seg = np.diff(self.waypoints, axis=0)
        lengths = np.linalg.norm(seg, axis=1)
        return seg, lengths, np.concatenate([[0.0], np.cumsum(lengths)])

    def duration(self) -> float:
        return float(self._arc()[2][-1] / self.speed)

    def pose(self, t: float) -> np.ndarray:
        seg, lengths, cum = self._arc()
        # Holders slow down and speed up; the speed varies between 0.2x and 1.8x nominal.
        tau = t - self.start
        warp = tau + self.speed_period / (2 * np.pi) * self.speed_variation * np.sin(
            2 * np.pi * tau / self.speed_period
        )
        s = np.clip(warp * self.speed, 0.0, cum[-1])
        k = min(int(np.searchsorted(cum, s, side="right")) - 1, len(seg) - 1)
        ground = self.waypoints[k] + seg[k] * ((s - cum[k]) / max(lengths[k], 1e-9))
        phase = 2 * np.pi * (t - self.start)
        z = self.height + self.height_amplitude * np.sin(phase / 17.0)
        centre = np.array([ground[0], ground[1], z])
        to_rig = self.face_toward - centre
        yaw = np.arctan2(to_rig[1], to_rig[0])
        pan = np.radians(self.pan_amplitude_deg) * np.sin(phase / 11.0)
        tilt = np.radians(self.tilt_amplitude_deg) * np.sin(phase / 7.0)
        # Board +z (front face) points along the facing direction.
        facing = np.array(
            [
                np.cos(yaw + pan) * np.cos(tilt),
                np.sin(yaw + pan) * np.cos(tilt),
                np.sin(tilt),
            ]
        )
        return geometry.pose(
            geometry.frame_from_normal(facing, np.array([0.0, 0.0, 1.0])), centre
        )


@dataclass
class Scene:
    sensors: list[SimSensor]
    boards: list[SimBoard]
    trajectories: dict[str, Trajectory]
    noise: Noise = field(default_factory=Noise)
    seed: int = 0

    def sensor_list(self) -> list[Sensor]:
        return [
            Sensor(
                s.name,
                s.kind,
                s.name,
                s.ptp,
                s.camera_matrix,
                s.image_size if s.kind == "camera" else None,
            )
            for s in self.sensors
        ]


@dataclass
class GroundTruth:
    poses: dict[str, np.ndarray]
    offsets: dict[str, float]

    def relative(self, reference: str) -> dict[str, np.ndarray]:
        inv = geometry.invert(self.poses[reference])
        return {n: inv @ p for n, p in self.poses.items()}


def camera_pose(position, yaw_deg: float, pitch_deg: float = 0.0) -> np.ndarray:
    """Optical-frame camera (z forward, x right, y down) looking along ``yaw``."""
    optical = np.column_stack([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]])
    yaw, pitch = np.radians(yaw_deg), np.radians(pitch_deg)
    rz = np.array(
        [[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]]
    )
    ry = np.array(
        [
            [np.cos(pitch), 0, np.sin(pitch)],
            [0, 1, 0],
            [-np.sin(pitch), 0, np.cos(pitch)],
        ]
    )
    return geometry.pose(rz @ ry @ optical, np.asarray(position, dtype=float))


def lidar_pose(position, yaw_deg: float = 0.0, roll_deg: float = 0.0) -> np.ndarray:
    yaw, roll = np.radians(yaw_deg), np.radians(roll_deg)
    rz = np.array(
        [[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]]
    )
    rx = np.array(
        [[1, 0, 0], [0, np.cos(roll), -np.sin(roll)], [0, np.sin(roll), np.cos(roll)]]
    )
    return geometry.pose(rz @ rx, np.asarray(position, dtype=float))


def intrinsics(width=1280, height=720, fov_h_deg=90.0) -> np.ndarray:
    f = (width / 2) / np.tan(np.radians(fov_h_deg) / 2)
    return np.array([[f, 0, width / 2], [0, f, height / 2], [0, 0, 1.0]])


def default_scene(
    seed: int = 0,
    offsets: dict[str, float] | None = None,
    outlier_fraction: float = 0.0,
    collinear: bool = False,
    top_ring_spacing_deg: float = 0.0,
    report_covariance: bool = True,
) -> Scene:
    """Two LiDARs and two cameras on a vehicle, one 0.6 m board walked in front of it."""
    offsets = {} if offsets is None else offsets
    k = intrinsics()
    sensors = [
        SimSensor(
            "top_lidar",
            "lidar",
            lidar_pose([0.0, 0.0, 1.9], 0.0),
            10.0,
            offsets.get("top_lidar", 0.0),
            fov_v_deg=40.0,
            max_range=30.0,
            ring_spacing_deg=top_ring_spacing_deg,
        ),
        SimSensor(
            "front_lidar",
            "lidar",
            lidar_pose([2.2, 0.1, 0.9], 2.0, 1.0),
            10.0,
            offsets.get("front_lidar", 0.0),
            fov_h_deg=120.0,
            fov_v_deg=25.0,
            max_range=30.0,
        ),
        SimSensor(
            "left_camera",
            "camera",
            camera_pose([1.6, 0.4, 1.5], 35.0, 5.0),
            15.0,
            offsets.get("left_camera", 0.0),
            camera_matrix=k,
            fov_h_deg=90.0,
            fov_v_deg=60.0,
        ),
        SimSensor(
            "right_camera",
            "camera",
            camera_pose([1.6, -0.4, 1.5], -35.0, 5.0),
            15.0,
            offsets.get("right_camera", 0.0),
            camera_matrix=k,
            fov_h_deg=90.0,
            fov_v_deg=60.0,
        ),
    ]
    if collinear:
        waypoints = np.array([[5.0, -3.0], [5.0, 3.0]])
        traj = Trajectory(
            waypoints,
            height_amplitude=0.0,
            pan_amplitude_deg=0.0,
            tilt_amplitude_deg=0.0,
        )
    else:
        waypoints = np.array(
            [
                [4.5, -3.5],
                [7.5, -1.0],
                [5.0, 1.0],
                [8.0, 3.5],
                [6.0, 4.0],
                [4.0, 2.0],
                [6.5, 0.0],
                [4.5, -2.0],
                [7.0, -3.5],
            ]
        )
        traj = Trajectory(waypoints)
    board = SimBoard("board", 0.6, 0.5)
    return Scene(
        sensors,
        [board],
        {"board": traj},
        Noise(outlier_fraction=outlier_fraction, report_covariance=report_covariance),
        seed,
    )


def _hidden(scene, board, inv_sensor, t, centre) -> bool:
    """Whether another board, nearer to the sensor, covers this board's centre."""
    ray = centre / np.linalg.norm(centre)
    for other in scene.boards:
        if other is board:
            continue
        traj = scene.trajectories[other.name]
        if not traj.start <= t <= traj.start + traj.duration():
            continue
        oc = (inv_sensor @ traj.pose(t))[:3, 3]
        along = float(oc @ ray)
        if (
            0 < along < np.linalg.norm(centre)
            and np.linalg.norm(oc - along * ray) < other.side / 2
        ):
            return True
    return False


def _across_rings(centre: np.ndarray) -> np.ndarray:
    """Unit vector perpendicular to the ray, in its vertical plane (sensor z up)."""
    ray = centre / np.linalg.norm(centre)
    up = np.array([0.0, 0.0, 1.0]) - ray[2] * ray
    return up / np.linalg.norm(up)


def simulate(scene: Scene) -> tuple[list[Sensor], list[Observation], GroundTruth]:
    rng = np.random.default_rng(scene.seed)
    noise = scene.noise
    observations: list[Observation] = []
    for board in scene.boards:
        traj = scene.trajectories[board.name]
        t0, t1 = traj.start, traj.start + traj.duration()
        for sensor in scene.sensors:
            inv = geometry.invert(sensor.pose)
            for true_t in np.arange(t0, t1, 1.0 / sensor.rate):
                t_s_b = inv @ traj.pose(true_t)
                centre = t_s_b[:3, 3]
                rng_m = np.linalg.norm(centre)
                if rng_m > sensor.max_range or rng_m < 0.5:
                    continue
                if sensor.kind == "camera":
                    if centre[2] <= 0:
                        continue
                    az = np.degrees(np.arctan2(centre[0], centre[2]))
                    el = np.degrees(np.arctan2(-centre[1], centre[2]))
                else:
                    az = np.degrees(np.arctan2(centre[1], centre[0]))
                    el = np.degrees(
                        np.arctan2(centre[2], np.hypot(centre[0], centre[1]))
                    )
                if abs(az) > sensor.fov_h_deg / 2 or abs(el) > sensor.fov_v_deg / 2:
                    continue
                normal = t_s_b[:3, 2]
                cos_inc = np.dot(normal, -centre) / rng_m
                if cos_inc <= np.cos(np.radians(noise.max_incidence_deg)):
                    continue  # back face (holder) or grazing
                if noise.board_occlusion and _hidden(scene, board, inv, true_t, centre):
                    continue
                stamp = float(true_t + sensor.offset)
                if sensor.kind == "lidar":
                    sigma = noise.lidar_centre + noise.lidar_centre_per_m * rng_m
                    c = centre + rng.normal(0, sigma, 3)
                    centre_cov = sigma**2 * np.eye(3)
                    if sensor.ring_spacing_deg > 0:
                        spacing = np.radians(sensor.ring_spacing_deg)
                        gap = spacing * rng_m
                        up = _across_rings(centre)
                        phase = np.radians(el) / spacing
                        bias = (
                            noise.ring_bias * gap * 2 * (phase - np.floor(phase) - 0.5)
                        )
                        c = c + bias * up
                        centre_cov = centre_cov + (
                            (noise.ring_bias * gap) ** 2 / 3
                        ) * np.outer(up, up)
                    n = normal + rng.normal(0, noise.lidar_normal, 3)
                    n /= np.linalg.norm(n)
                    normal_cov = noise.lidar_normal**2 * (np.eye(3) - np.outer(n, n))
                    if (
                        rng.random() < noise.outlier_fraction
                        and "lidar" in noise.outlier_kinds
                    ):
                        c = c + rng.uniform(-1.0, 1.0, 3)
                    claims = scene.boards if noise.claim_all_targets else [board]
                    occluded = rng.random() < noise.occlusion_fraction
                    for target in claims:
                        fade = max(0.0, 1.0 - rng_m / noise.distinguish_range_m)
                        rms = noise.fit_rms * abs(
                            1 + 0.2 * rng.normal()
                        ) + fade * noise.fit_rms_per_side_m * abs(
                            target.side - board.side
                        )
                        if occluded and target is board:
                            rms *= noise.occlusion_factor
                        observations.append(
                            LidarObservation(
                                sensor.name,
                                stamp,
                                target.name,
                                c,
                                n,
                                float(rms),
                                centre_cov=centre_cov
                                if noise.report_covariance
                                else None,
                                normal_cov=normal_cov
                                if noise.report_covariance
                                else None,
                            )
                        )
                else:
                    pts = geometry.transform_points(t_s_b, board.marker_points())
                    k = sensor.camera_matrix
                    px = np.column_stack(
                        [
                            k[0, 0] * pts[:, 0] / pts[:, 2] + k[0, 2],
                            k[1, 1] * pts[:, 1] / pts[:, 2] + k[1, 2],
                        ]
                    )
                    w, h = sensor.image_size
                    if np.any(px < 0) or np.any(px[:, 0] >= w) or np.any(px[:, 1] >= h):
                        continue
                    px = px + rng.normal(0, noise.pixel, px.shape)
                    if (
                        rng.random() < noise.outlier_fraction
                        and "camera" in noise.outlier_kinds
                    ):
                        px = px + rng.uniform(-40, 40, 2)
                    observations.append(
                        CameraObservation(
                            sensor.name,
                            stamp,
                            board.name,
                            px,
                            board.marker_points(),
                            (0,),
                        )
                    )
    truth = GroundTruth(
        {s.name: s.pose for s in scene.sensors},
        {s.name: s.offset for s in scene.sensors},
    )
    return scene.sensor_list(), observations, truth


def two_board_scene(
    seed: int = 0,
    offsets: dict[str, float] | None = None,
    occlusion_fraction: float = 0.0,
) -> Scene:
    """Two people walking two boards of different sizes in front of the default rig.

    Every LiDAR runs one detector per target, so each visible board is claimed by
    both detectors; identity has to come from which model fits better.
    """
    scene = default_scene(seed=seed, offsets=offsets)
    small = SimBoard("small_board", 0.6, 0.5)
    large = SimBoard("large_board", 0.9, 0.75)
    # A second person walks with their own gait: another speed, rhythm and wrist.
    second = Trajectory(
        np.array(
            [[8.0, 3.0], [5.5, 0.5], [7.5, -2.5], [5.0, -4.0], [8.5, -0.5], [6.0, 3.5]]
        ),
        start=scene.trajectories["board"].start,
        speed=0.3,
        speed_period=5.5,
        pan_amplitude_deg=22.0,
        tilt_amplitude_deg=12.0,
        height=1.55,
    )
    scene.boards = [small, large]
    scene.trajectories = {
        "small_board": scene.trajectories["board"],
        "large_board": second,
    }
    scene.noise = Noise(claim_all_targets=True, occlusion_fraction=occlusion_fraction)
    return scene


def several_board_scene(
    seed: int = 0,
    scenario: str = "two",
    occlusion_fraction: float = 0.0,
) -> Scene:
    """Identity stress scenes (#31). ``scenario`` is one of:

    - ``two``: 0.6 m and 0.9 m boards, independent paths;
    - ``crossing``: the same two boards walked through each other's path at once;
    - ``three``: 0.6, 0.9 and 1.2 m boards;
    - ``far``: two boards walked near the LiDARs' size-distinguishing range limit;
    - ``equal_one_lidar``: two 0.6 m boards, one LiDAR, two cameras.
    """
    scene = two_board_scene(seed=seed, occlusion_fraction=occlusion_fraction)
    base = scene.trajectories["small_board"]
    if scenario == "crossing":
        a = Trajectory(
            np.array([[5.0, -4.0], [7.5, 4.0], [5.0, -4.0]]), start=base.start
        )
        b = Trajectory(
            np.array([[7.5, -4.0], [5.0, 4.0], [7.5, -4.0]]),
            start=base.start,
            speed=0.27,
            speed_period=6.0,
            pan_amplitude_deg=22.0,
        )
        scene.trajectories = {"small_board": a, "large_board": b}
    elif scenario == "three":
        huge = SimBoard("huge_board", 1.2, 1.0)
        scene.boards = [*scene.boards, huge]
        scene.trajectories["huge_board"] = Trajectory(
            np.array([[9.0, 0.0], [6.5, 3.0], [9.5, 2.0], [7.0, -3.0], [9.0, -1.0]]),
            start=base.start,
        )
    elif scenario == "far":
        scene.noise.distinguish_range_m = 9.0
    elif scenario == "equal_one_lidar":
        twin = SimBoard("twin_board", 0.6, 0.5)
        scene.boards = [scene.boards[0], twin]
        scene.trajectories = {
            "small_board": base,
            "twin_board": scene.trajectories["large_board"],
        }
        scene.sensors = [s for s in scene.sensors if s.name != "front_lidar"]
    elif scenario != "two":
        raise ValueError(f"unknown scenario {scenario!r}")
    return scene
