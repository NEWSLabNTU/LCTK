"""Sensor-level simulator: render a scene into a rosbag2 recording (Constellation #16).

The observation-level simulator (``sim.py``) hands the solver centres, normals and
corners directly. This one renders what the sensors themselves would publish, so the
whole chain runs against ground truth: board detectors, the ArUco locator, the
synchronisation and the joint solve.

- LiDAR: ``PointCloud2`` from ray casting a solid board, the ground and a back wall.
  A spinning LiDAR (``ring_spacing_deg`` > 0) scans 32 rings over 360 deg in 0.1 s,
  each point stamped with its own time (``time_stamp``, UINT32 ns, as Nebula
  publishes), and the board is placed where it was at that time. A dense LiDAR scans
  a raster over its field of view.
- Camera: ``CompressedImage`` (JPEG) of the plate with the Target Definition's own
  ArUco marker, warped into the image through the camera model, plus ``CameraInfo``
  (K, zero distortion, P = K).

The board stays out of sight for the first ``warmup_s`` so background-subtracting
detectors learn an empty scene first, as an operator walking in would allow.

Only solid targets are rendered; cutouts are not modelled.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from . import geometry
from .sim import Scene, SimSensor

VLP32C_ELEVATIONS_DEG = np.linspace(-25.0, 15.0, 32)


@dataclass
class RenderOptions:
    warmup_s: float = 3.0
    ground_z: float = 0.0
    wall_x: float = 14.0
    lidar_range_noise: float = 0.015
    pixel_noise: float = 3.0
    jpeg_quality: int = 90
    azimuth_step_deg: float = 0.2
    raster_step_deg: float = 0.2


def _plate_side(target) -> float:
    return target.plate.side_um / 1e6


def _rays_spinning(step_deg: float):
    az = np.radians(np.arange(0.0, 360.0, step_deg))
    el = np.radians(VLP32C_ELEVATIONS_DEG)
    az_g, el_g = np.meshgrid(az, el, indexing="ij")  # (n_az, n_el)
    dirs = np.stack(
        [np.cos(el_g) * np.cos(az_g), np.cos(el_g) * np.sin(az_g), np.sin(el_g)],
        axis=-1,
    )
    return dirs, az_g


def _rays_raster(sensor: SimSensor, step_deg: float):
    az = np.radians(
        np.arange(-sensor.fov_h_deg / 2, sensor.fov_h_deg / 2 + 1e-9, step_deg)
    )
    el = np.radians(
        np.arange(-sensor.fov_v_deg / 2, sensor.fov_v_deg / 2 + 1e-9, step_deg)
    )
    az_g, el_g = np.meshgrid(az, el, indexing="ij")
    dirs = np.stack(
        [np.cos(el_g) * np.cos(az_g), np.cos(el_g) * np.sin(az_g), np.sin(el_g)],
        axis=-1,
    )
    return dirs, az_g


def _cast(dirs, origin_w, rot_w, boards_s, opts):
    """Ranges along sensor-frame ``dirs`` to the nearest of the boards, ground and wall.

    ``boards_s`` lists (board pose in the sensor frame, plate side) of visible boards.
    """
    d_w = dirs @ rot_w.T
    rng = np.full(dirs.shape[:-1], np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        s_ground = (opts.ground_z - origin_w[2]) / d_w[..., 2]
        rng = np.where(
            (s_ground > 0.5) & (s_ground < 60), np.minimum(rng, s_ground), rng
        )
        s_wall = (opts.wall_x - origin_w[0]) / d_w[..., 0]
        rng = np.where((s_wall > 0.5) & (s_wall < 60), np.minimum(rng, s_wall), rng)
        for board_pose_s, side in boards_s:
            c, n = board_pose_s[:3, 3], board_pose_s[:3, 2]
            s_board = (n @ c) / (dirs @ n)
            hit = dirs * s_board[..., None]
            local = (hit - c) @ board_pose_s[:3, :3]
            inside = (np.abs(local[..., 0]) + np.abs(local[..., 1])) <= side / np.sqrt(
                2
            )
            ok = inside & (s_board > 0.5) & (s_board < rng)
            rng = np.where(ok, s_board, rng)
    return rng


def _cast_single(dirs, origin_w, rot_w, board_pose_s, side, opts, show_board):
    """Ranges along sensor-frame ``dirs`` to the nearest of board, ground and wall."""
    d_w = dirs @ rot_w.T
    rng = np.full(dirs.shape[:-1], np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        s_ground = (opts.ground_z - origin_w[2]) / d_w[..., 2]
        rng = np.where(
            (s_ground > 0.5) & (s_ground < 60), np.minimum(rng, s_ground), rng
        )
        s_wall = (opts.wall_x - origin_w[0]) / d_w[..., 0]
        rng = np.where((s_wall > 0.5) & (s_wall < 60), np.minimum(rng, s_wall), rng)
        if show_board:
            c, n = board_pose_s[:3, 3], board_pose_s[:3, 2]
            s_board = (n @ c) / (dirs @ n)
            hit = dirs * s_board[..., None]
            local = (hit - c) @ board_pose_s[:3, :3]
            inside = (np.abs(local[..., 0]) + np.abs(local[..., 1])) <= side / np.sqrt(
                2
            )
            ok = inside & (s_board > 0.5) & (s_board < rng)
            rng = np.where(ok, s_board, rng)
    return rng


def render_lidar(sensor, traj, side, t0, rng_gen, opts, period=0.1):
    """One sweep starting at ``t0`` (true time): (points (N,3), relative times (N,)).

    ``traj``/``side`` may instead be lists, one entry per board."""
    trajs = traj if isinstance(traj, list) else [traj]
    sides = side if isinstance(side, list) else [side]
    rot_w, origin_w = sensor.pose[:3, :3], sensor.pose[:3, 3]
    inv = geometry.invert(sensor.pose)
    if sensor.ring_spacing_deg > 0:
        dirs, az = _rays_spinning(opts.azimuth_step_deg)
        rel = (az / (2 * np.pi)) * period
    else:
        dirs, az = _rays_raster(sensor, opts.raster_step_deg)
        rel = np.zeros(az.shape)
    ranges = np.full(az.shape, np.inf)
    # Place the board where it was when each block of columns was scanned.
    blocks = np.array_split(np.arange(az.shape[0]), 36)
    for cols in blocks:
        t = t0 + float(rel[cols].mean())
        boards_s = [
            (inv @ tr.pose(t), sd)
            for tr, sd in zip(trajs, sides)
            if tr.start + opts.warmup_s <= t <= tr.start + opts.warmup_s + tr.duration()
        ]
        ranges[cols] = _cast(dirs[cols], origin_w, rot_w, boards_s, opts)
    hit = np.isfinite(ranges) & (ranges < sensor.max_range)
    r = ranges[hit] + rng_gen.normal(0, opts.lidar_range_noise, hit.sum())
    pts = dirs[hit] * r[:, None]
    return pts.astype(np.float32), rel[hit]


def _marker_texture(target, px_per_m: float = 1000.0):
    """The plate as an image in target-plane coordinates, and the plate -> texture map."""
    side = _plate_side(target)
    half = side / np.sqrt(2)
    size = int(np.ceil(2 * half * px_per_m))

    def to_px(xy):
        xy = np.asarray(xy, dtype=float)
        # texture column grows with -x (x points to the left corner), row with -y (up)
        return np.stack(
            [(half - xy[..., 0]) * px_per_m, (half - xy[..., 1]) * px_per_m], -1
        )

    texture = np.zeros((size, size), np.uint8)
    mask = np.zeros((size, size), np.uint8)
    diamond = to_px(np.array([[half, 0], [0, half], [-half, 0], [0, -half]]))
    cv2.fillConvexPoly(texture, diamond.astype(np.int32), 255)
    cv2.fillConvexPoly(mask, diamond.astype(np.int32), 255)
    dictionary = cv2.aruco.getPredefinedDictionary(
        getattr(cv2.aruco, target.fiducial.dictionary)
    )
    for marker_id, corners in target.marker_corners_by_id.items():
        n = 400
        marker = cv2.aruco.drawMarker(
            dictionary, marker_id, n, borderBits=target.fiducial.border_bits
        )
        src = np.float32([[0, 0], [n, 0], [n, n], [0, n]])
        dst = to_px(np.array([c[:2] for c in corners])).astype(np.float32)
        h = cv2.getPerspectiveTransform(src, dst)
        warped = cv2.warpPerspective(
            marker, h, (size, size), flags=cv2.INTER_NEAREST, borderValue=255
        )
        region = cv2.warpPerspective(
            np.full((n, n), 255, np.uint8), h, (size, size), flags=cv2.INTER_NEAREST
        )
        texture = np.where(region > 0, warped, texture)
    # target plane (x, y, 1) -> texture pixel
    plane_to_px = np.array(
        [[-px_per_m, 0, half * px_per_m], [0, -px_per_m, half * px_per_m], [0, 0, 1.0]]
    )
    return texture, mask, plane_to_px


def render_camera(sensor, board_pose_cam, texture, mask, plane_to_px, rng_gen, opts):
    """One camera frame; ``board_pose_cam`` etc. may be lists, one per board."""
    if isinstance(board_pose_cam, list):
        layers = list(zip(board_pose_cam, texture, mask, plane_to_px))
    else:
        layers = [(board_pose_cam, texture, mask, plane_to_px)]
    w, h = sensor.image_size
    image = np.full((h, w), 90, np.uint8)
    # Paint the farthest board first so nearer ones cover it.
    layers.sort(key=lambda layer: -np.inf if layer[0] is None else -layer[0][2, 3])
    for layer in layers:
        image = _paint(sensor, *layer, image)
    noisy = image.astype(np.float32) + rng_gen.normal(0, opts.pixel_noise, image.shape)
    return np.clip(noisy, 0, 255).astype(np.uint8)


def _paint(sensor, board_pose_cam, texture, mask, plane_to_px, image):
    w, h = sensor.image_size
    if board_pose_cam is not None and board_pose_cam[2, 3] > 0.3:
        k = sensor.camera_matrix
        r, t = board_pose_cam[:3, :3], board_pose_cam[:3, 3]
        plane_to_img = k @ np.column_stack([r[:, 0], r[:, 1], t])
        hmat = plane_to_img @ np.linalg.inv(plane_to_px)
        warped = cv2.warpPerspective(texture, hmat, (w, h), flags=cv2.INTER_LINEAR)
        region = cv2.warpPerspective(mask, hmat, (w, h), flags=cv2.INTER_LINEAR)
        alpha = region.astype(np.float32) / 255.0
        image = (alpha * warped + (1 - alpha) * image).astype(np.uint8)
    return image


def render(
    scene: Scene,
    target_path: str,
    out_dir: str | Path,
    opts: RenderOptions | None = None,
) -> dict:
    """Write ``out_dir/bag`` (rosbag2), ``truth.json`` and a ``session.yaml``."""
    import rclpy.serialization as ser
    from builtin_interfaces.msg import Time
    from lctk_target import load_target
    from rosbag2_py import (
        ConverterOptions,
        SequentialWriter,
        StorageOptions,
        TopicMetadata,
    )
    from sensor_msgs.msg import CameraInfo, CompressedImage, PointCloud2, PointField

    opts = RenderOptions() if opts is None else opts
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    # One Target Definition per board: a path for a single board, else a mapping.
    paths = (
        {scene.boards[0].name: target_path}
        if isinstance(target_path, (str, Path))
        else dict(target_path)
    )
    missing = [b.name for b in scene.boards if b.name not in paths]
    if missing:
        raise ValueError(f"no Target Definition for board(s) {missing}")
    targets = {name: load_target(path) for name, path in paths.items()}
    names = [b.name for b in scene.boards]
    sides = [_plate_side(targets[n]) for n in names]
    textures = [_marker_texture(targets[n]) for n in names]
    trajs = [scene.trajectories[n] for n in names]
    t_start = min(tr.start for tr in trajs)
    t_end = max(tr.start + opts.warmup_s + tr.duration() for tr in trajs)
    rng_gen = np.random.default_rng(scene.seed)
    epoch = 1_700_000_000.0  # bag stamps: a fixed, plausible wall-clock epoch

    writer = SequentialWriter()
    writer.open(
        StorageOptions(uri=str(out / "bag"), storage_id="sqlite3"),
        ConverterOptions("cdr", "cdr"),
    )
    topics = {}
    for s in scene.sensors:
        if s.kind == "lidar":
            topics[s.name] = {"points": f"/sim/{s.name}/points"}
            writer.create_topic(
                TopicMetadata(
                    topics[s.name]["points"], "sensor_msgs/msg/PointCloud2", "cdr"
                )
            )
        else:
            base = f"/sim/{s.name}/image_raw"
            topics[s.name] = {
                "image": f"{base}/compressed",
                "info": f"/sim/{s.name}/camera_info",
            }
            writer.create_topic(
                TopicMetadata(
                    topics[s.name]["image"], "sensor_msgs/msg/CompressedImage", "cdr"
                )
            )
            writer.create_topic(
                TopicMetadata(
                    topics[s.name]["info"], "sensor_msgs/msg/CameraInfo", "cdr"
                )
            )

    def stamp(t: float) -> Time:
        sec = int(np.floor(t))
        return Time(sec=sec, nanosec=int(np.rint((t - sec) * 1e9)) % 1_000_000_000)

    fields = [
        PointField(name="x", offset=0, datatype=7, count=1),
        PointField(name="y", offset=4, datatype=7, count=1),
        PointField(name="z", offset=8, datatype=7, count=1),
        PointField(name="intensity", offset=12, datatype=7, count=1),
        PointField(name="time_stamp", offset=16, datatype=6, count=1),
    ]
    events = []
    for s in scene.sensors:
        for t in np.arange(t_start, t_end, 1.0 / s.rate):
            events.append((float(t), s))
    events.sort(key=lambda e: e[0])
    for t, s in events:
        header_t = epoch + t + s.offset
        recv_ns = int((epoch + t + 0.02) * 1e9)  # recorded 20 ms after capture
        if s.kind == "lidar":
            pts, rel = render_lidar(s, trajs, sides, t, rng_gen, opts)
            rec = np.zeros(
                len(pts),
                dtype=[
                    ("x", "<f4"),
                    ("y", "<f4"),
                    ("z", "<f4"),
                    ("i", "<f4"),
                    ("t", "<u4"),
                ],
            )
            rec["x"], rec["y"], rec["z"] = pts[:, 0], pts[:, 1], pts[:, 2]
            rec["i"] = 50.0
            rec["t"] = np.round(rel * 1e9).astype(np.uint32)
            msg = PointCloud2(
                height=1,
                width=len(pts),
                fields=fields,
                is_bigendian=False,
                point_step=20,
                row_step=20 * len(pts),
                data=rec.tobytes(),
                is_dense=True,
            )
            msg.header.stamp, msg.header.frame_id = stamp(header_t), s.name
            writer.write(topics[s.name]["points"], ser.serialize_message(msg), recv_ns)
        else:
            poses = [
                geometry.invert(s.pose) @ tr.pose(t)
                if tr.start + opts.warmup_s
                <= t
                <= tr.start + opts.warmup_s + tr.duration()
                else None
                for tr in trajs
            ]
            image = render_camera(
                s,
                poses,
                [tx[0] for tx in textures],
                [tx[1] for tx in textures],
                [tx[2] for tx in textures],
                rng_gen,
                opts,
            )
            ok, jpeg = cv2.imencode(
                ".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, opts.jpeg_quality]
            )
            if not ok:
                raise RuntimeError(f"JPEG encoding failed for {s.name} at t={t:.3f}")
            frame = f"{s.name}_optical_frame"
            img = CompressedImage(format="jpeg", data=jpeg.tobytes())
            img.header.stamp, img.header.frame_id = stamp(header_t), frame
            writer.write(topics[s.name]["image"], ser.serialize_message(img), recv_ns)
            k = s.camera_matrix
            info = CameraInfo(
                width=s.image_size[0],
                height=s.image_size[1],
                distortion_model="plumb_bob",
                d=[0.0] * 5,
                k=k.flatten().tolist(),
                r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                p=[
                    float(k[0, 0]),
                    0.0,
                    float(k[0, 2]),
                    0.0,
                    0.0,
                    float(k[1, 1]),
                    float(k[1, 2]),
                    0.0,
                    0.0,
                    0.0,
                    1.0,
                    0.0,
                ],
            )
            info.header.stamp, info.header.frame_id = stamp(header_t), frame
            writer.write(topics[s.name]["info"], ser.serialize_message(info), recv_ns)
    del writer

    reference = scene.sensors[0].name
    truth = {
        "reference": reference,
        "poses": {s.name: s.pose.tolist() for s in scene.sensors},
        "offsets": {s.name: s.offset for s in scene.sensors},
    }
    (out / "truth.json").write_text(json.dumps(truth, indent=2))
    _write_session(out, scene, topics, paths, reference)
    _write_project(out, scene, paths, reference)
    return truth


def _write_project(out: Path, scene: Scene, paths: dict, reference: str) -> None:
    """An lctk project over the rendered bag: `lctk --project <out> run`.

    Topics are left to discovery (each carries its sensor's name), so the project
    also shows what a minimal lctk.yaml looks like. Every simulated LiDAR is mounted
    z-up like a VLP-32C, hence that model's detector preset for all of them.
    """
    lines = [
        "# Rendered by lctk_constellation.sensor_sim; truth.json holds the true poses.",
        "# Score a run with: constellation score runs/latest/solution.json truth.json",
        "name: rendered",
        "rig:",
    ]
    for s in scene.sensors:
        model = ", model: vlp32c" if s.kind == "lidar" else ""
        lines.append(f"  {s.name}: {{ type: {s.kind}{model} }}")
    lines += [
        "targets:",
        *[f"  - {path}" for path in paths.values()],
        "recordings:",
        "  rendered: { bag: bag }",
        "calibrate:",
        f"  reference: {reference}",
        "  solve_period_s: 20.0",
    ]
    (out / "lctk.yaml").write_text("\n".join(lines) + "\n")
    (out / ".gitignore").write_text("runs/\n.lctk/\n")


def _write_session(
    out: Path, scene: Scene, topics: dict, paths: dict, reference: str
) -> None:
    lines = [
        "name: rendered",
        "description: Rendered by lctk_constellation.sensor_sim, with truth.json beside it.",
        "solver_mode: constellation",
        "data:",
        "  kind: bag",
        "  path: $(session-dir)/bag",
        "devices:",
        "  lidars:",
    ]
    for s in scene.sensors:
        if s.kind == "lidar":
            # Every simulated LiDAR is mounted z-up; the Seyond preset assumes the real
            # Falcon's x-up mounting and would reject every board on up-alignment.
            preset = "velodyne"
            lines += [
                f"    {s.name}:",
                f"      pointcloud_topic: {topics[s.name]['points']}",
                f"      detector_config: $(find-pkg-share lctk_launch)/config/board/solid_600/{preset}.json5",
            ]
    lines.append("  cameras:")
    for s in scene.sensors:
        if s.kind == "camera":
            lines += [
                f"    {s.name}:",
                f"      image_topic: {topics[s.name]['image']}",
                "      transport: compressed",
            ]
    lidars = [s.name for s in scene.sensors if s.kind == "lidar"]
    cameras = [s.name for s in scene.sensors if s.kind == "camera"]
    pairs = [[a, b] for a in lidars for b in cameras] + [
        [a, b] for i, a in enumerate(lidars) for b in lidars[i + 1 :]
    ]
    lines += [
        "markers:",
        *[
            line
            for name, path in paths.items()
            for line in (
                f"  {name}:",
                f"    target_config: {path}",
                "    detector_config: $(find-pkg-share lctk_launch)/config/board/solid_600/velodyne.json5",
                "    pairs:",
                *[f"      - [{a}, {b}]" for a, b in pairs],
            )
        ],
        "sync: { tolerance_ms: 50, queue_size: 100, drop_policy: reject_new }",
        "constellation:",
        f"  reference: {reference}",
        "  output_dir: $(session-dir)/out",
        "  solve_period_s: 20.0",
    ]
    (out / "session.yaml").write_text("\n".join(lines) + "\n")
