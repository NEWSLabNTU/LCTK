"""Board-identity rules and LiDAR resolution profiles (Constellation #3).

A camera reads which board it sees from the ArUco ids. A LiDAR cannot: it tells boards
apart only by which Target Definition's model fits the cluster better, which needs
boards that differ physically: in plate size, or for hollow targets in their cutouts.
These rules refuse, before any data flows, a session whose LiDARs could not tell its
boards apart, and report up to what range each pair of targets stays distinguishable
for a given LiDAR.

Range model: two targets are told apart by a feature of size ``gap`` (half the side
difference, or the smallest cutout radius that differs). A LiDAR resolves it while
its sample spacing, ``range * tan(resolution)`` along its coarser axis, is no larger
than the gap. The profiles are nominal datasheet resolutions and are approximate;
``angular_resolution_deg`` on a device overrides its profile.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from itertools import combinations

# Nominal (horizontal, vertical) angular resolution in degrees.
LIDAR_PROFILES: dict[str, tuple[float, float]] = {
    # Velodyne VLP-32C at 10 Hz: 0.2 deg azimuth; 32 rings over 40 deg, 0.33 deg at
    # their densest and about 1.33 deg on average across the field.
    "vlp32c": (0.2, 1.33),
    # Seyond Falcon K: image-like scan, about 0.06 deg x 0.07 deg in the ROI.
    "falcon_k": (0.06, 0.07),
    # Seyond Robin W: wide-angle solid-state, about 0.1 deg x 0.2 deg.
    "robin_w": (0.1, 0.2),
    # Ouster OS1-128: 0.18 deg (2048 columns) x 0.35 deg.
    "os1_128": (0.18, 0.35),
}

# Smallest physical difference two targets may have for LiDAR identity at all.
MIN_SIDE_GAP_M = 0.10


@dataclass(frozen=True)
class TargetPair:
    a: str  # marker names
    b: str
    gap_m: float  # size of the distinguishing feature
    reason: str


def resolution_deg(profile: str | None, override) -> tuple[float, float] | None:
    if override is not None:
        h, v = (float(x) for x in override)
        if not (h > 0 and v > 0):
            raise ValueError("angular_resolution_deg must be two positive numbers")
        return h, v
    if profile is None:
        return None
    if profile not in LIDAR_PROFILES:
        raise ValueError(
            f"unknown LiDAR profile {profile!r}; known profiles: "
            f"{', '.join(sorted(LIDAR_PROFILES))}, or set angular_resolution_deg"
        )
    return LIDAR_PROFILES[profile]


def distinguishable_range_m(gap_m: float, resolution: tuple[float, float]) -> float:
    return gap_m / math.tan(math.radians(max(resolution)))


def _cutouts(target) -> tuple:
    return tuple(
        sorted(
            (c.x_um, c.y_um, c.radius_um) for c in target.plate.surface.circular_cutouts
        )
    )


def target_pair(name_a: str, target_a, name_b: str, target_b) -> TargetPair:
    side_gap = abs(target_a.plate.side_um - target_b.plate.side_um) / 1e6
    if side_gap >= MIN_SIDE_GAP_M:
        return TargetPair(
            name_a, name_b, side_gap / 2, f"sides differ by {side_gap * 1000:.0f} mm"
        )
    cut_a, cut_b = _cutouts(target_a), _cutouts(target_b)
    if cut_a != cut_b:
        differing = set(cut_a) ^ set(cut_b)
        radius = min(r for _, _, r in differing) / 1e6
        return TargetPair(name_a, name_b, radius, "cutout layouts differ")
    return TargetPair(name_a, name_b, 0.0, "same size and surface")


def check(
    markers: dict, targets: dict, lidar_markers: set[str], n_lidars: int
) -> list[TargetPair]:
    """Refuse sessions LiDARs or cameras could not disambiguate; return target pairs.

    ``markers`` maps marker name to its target's semantic hash, ``targets`` hash to the
    loaded target. Markers with the same target (whatever file holds it) are one
    physical board.
    """
    by_file: dict[str, list[str]] = {}
    for name, path in markers.items():
        by_file.setdefault(path, []).append(name)
    distinct = {names[0]: path for path, names in by_file.items()}

    owner: dict[int, str] = {}
    for name, path in distinct.items():
        for marker_id in targets[path].fiducial.marker_ids:
            if marker_id in owner:
                raise ValueError(
                    f"ArUco id {marker_id} is on both marker {owner[marker_id]!r} and "
                    f"marker {name!r}, which name different Target Definitions. A camera "
                    "could not tell those boards apart; give every board its own ids."
                )
            owner[marker_id] = name

    seen_by_lidar = {
        n: p for n, p in distinct.items() if set(by_file[p]) & lidar_markers
    }
    pairs = [
        target_pair(a, targets[seen_by_lidar[a]], b, targets[seen_by_lidar[b]])
        for a, b in combinations(sorted(seen_by_lidar), 2)
    ]
    if n_lidars >= 2:
        for pair in pairs:
            if pair.gap_m <= 0:
                raise ValueError(
                    f"markers {pair.a!r} and {pair.b!r} are observed by LiDARs and their "
                    f"targets have the {pair.reason}. With {n_lidars} LiDARs the boards "
                    "must be told apart by shape alone: make their plate sides differ by "
                    f"at least {MIN_SIDE_GAP_M * 1000:.0f} mm, or use different cutouts."
                )
    return pairs
