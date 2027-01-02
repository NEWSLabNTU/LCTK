"""Publish a folder of timestamp-named images as Image + CameraInfo, then exit.

File names carry the time: `<seconds>.<fraction>.<ext>` or `<nanoseconds>.<ext>`.
Each image is published with that stamp, in stamp order, paced by the gaps between
stamps (divided by `rate`). CameraInfo comes from a ROS camera_info YAML and is
published with every image, stamped alike. Files whose names are not stamps are
skipped and counted. `fps` above zero keeps at most that many images per second of
stamps (see `decimate`); 0 keeps every image.

Parameters: folder, camera_info, frame_id, rate (1.0), fps (0), wait_for_subscribers_s (10).
"""

from __future__ import annotations

import itertools
import re
import sys
import time
from pathlib import Path

import yaml

EXTENSIONS = {".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff"}
_SECONDS = re.compile(r"^\d+\.\d+$")
_NANOSECONDS = re.compile(r"^\d{16,}$")


def stamp_of(path: Path) -> int | None:
    """The stamp a file name carries, in nanoseconds; None when it carries none."""
    stem = path.stem
    if _NANOSECONDS.match(stem):
        return int(stem)
    if _SECONDS.match(stem):
        whole, fraction = stem.split(".")
        return int(whole) * 1_000_000_000 + int(fraction.ljust(9, "0")[:9])
    return None


def list_images(folder: Path) -> tuple[list[tuple[int, Path]], int]:
    """(stamp, path) in stamp order, and how many files were skipped."""
    images, skipped = [], 0
    for path in sorted(folder.iterdir()):
        if not path.is_file() or path.suffix.lower() not in EXTENSIONS:
            continue
        stamp = stamp_of(path)
        if stamp is None:
            skipped += 1
            continue
        images.append((stamp, path))
    images.sort()
    return images, skipped


def decimate(images: list[tuple[int, Path]], fps: float) -> list[tuple[int, Path]]:
    """At most about `fps` images per second of stamps, kept evenly.

    An image is kept when at least 1/fps has passed since the last kept one, less
    half the folder's median frame gap, so stamp jitter neither skips a frame that
    arrives a little early nor lets kept frames drift. `fps` of 0 or below keeps
    every image.
    """
    if fps <= 0 or len(images) < 2:
        return list(images)
    gaps = sorted(b[0] - a[0] for a, b in itertools.pairwise(images))
    tolerance = gaps[len(gaps) // 2] / 2
    minimum = 1e9 / fps - tolerance
    kept = [images[0]]
    for stamp, path in images[1:]:
        if stamp - kept[-1][0] >= minimum:
            kept.append((stamp, path))
    return kept


def read_camera_info(path: Path) -> dict:
    """The fields of a ROS camera_info YAML, as CameraInfo wants them."""
    raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    try:
        return {
            "width": int(raw["image_width"]),
            "height": int(raw["image_height"]),
            "distortion_model": str(raw.get("distortion_model", "plumb_bob")),
            "d": [float(v) for v in raw["distortion_coefficients"]["data"]],
            "k": [float(v) for v in raw["camera_matrix"]["data"]],
            "r": [
                float(v)
                for v in (raw.get("rectification_matrix") or {}).get(
                    "data", [1, 0, 0, 0, 1, 0, 0, 0, 1]
                )
            ],
            "p": [float(v) for v in raw["projection_matrix"]["data"]],
        }
    except (KeyError, TypeError) as error:
        raise ValueError(f"{path}: not a camera_info YAML ({error})") from error


def main(argv: list[str] | None = None) -> int:
    import cv2
    import rclpy
    from builtin_interfaces.msg import Time
    from sensor_msgs.msg import CameraInfo, Image

    rclpy.init(args=argv if argv is not None else sys.argv)
    node = rclpy.create_node("image_folder_publisher")
    try:
        folder = Path(node.declare_parameter("folder", "").value)
        info_path = Path(node.declare_parameter("camera_info", "").value)
        frame_id = node.declare_parameter("frame_id", "camera_optical_frame").value
        rate = float(node.declare_parameter("rate", 1.0).value)
        fps = float(node.declare_parameter("fps", 0.0).value)
        wait_s = float(node.declare_parameter("wait_for_subscribers_s", 10.0).value)
        if not folder.is_dir():
            node.get_logger().error(f"folder '{folder}' does not exist")
            return 1
        if rate <= 0:
            node.get_logger().error(f"rate must be > 0, not {rate}")
            return 1
        intrinsics = read_camera_info(info_path)
        images, skipped = list_images(folder)
        if not images:
            node.get_logger().error(f"no timestamp-named images in '{folder}'")
            return 1
        if fps > 0:
            total = len(images)
            images = decimate(images, fps)
            node.get_logger().info(
                f"fps {fps:g}: keeping {len(images)} of {total} images"
            )
        if skipped:
            node.get_logger().warn(
                f"skipped {skipped} file(s) whose names are no stamp"
            )
        image_pub = node.create_publisher(Image, "image_raw", 10)
        info_pub = node.create_publisher(CameraInfo, "camera_info", 10)

        # A volatile subscriber that arrives late gets nothing already sent.
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline and (
            image_pub.get_subscription_count() == 0
            or info_pub.get_subscription_count() == 0
        ):
            rclpy.spin_once(node, timeout_sec=0.05)

        node.get_logger().info(f"publishing {len(images)} images from '{folder}'")
        first_stamp = images[0][0]
        start = time.monotonic()
        for stamp, path in images:
            due = start + (stamp - first_stamp) / 1e9 / rate
            delay = due - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            pixels = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
            if pixels is None:
                node.get_logger().warn(f"cannot read '{path}'; skipped")
                continue
            header_stamp = Time(
                sec=stamp // 1_000_000_000, nanosec=stamp % 1_000_000_000
            )
            image = Image()
            image.header.stamp = header_stamp
            image.header.frame_id = frame_id
            image.height, image.width = pixels.shape[:2]
            channels = 1 if pixels.ndim == 2 else pixels.shape[2]
            if pixels.dtype != "uint8":
                node.get_logger().error(f"'{path}': only 8-bit images are supported")
                return 1
            image.encoding = {1: "mono8", 3: "bgr8", 4: "bgra8"}[channels]
            image.step = image.width * channels
            image.data = pixels.tobytes()
            info = CameraInfo(**intrinsics)
            info.header = image.header
            image_pub.publish(image)
            info_pub.publish(info)
        time.sleep(0.5)  # let the last messages leave
        node.get_logger().info("done")
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
