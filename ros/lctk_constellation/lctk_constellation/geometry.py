"""Rigid-transform helpers shared by every Constellation stage.

A pose is a 4x4 homogeneous matrix ``T_a_b`` that maps points in frame ``b`` into
frame ``a``. Optimisation parameters use a 6-vector ``(rotation vector, translation)``.
"""

from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation


def pose(rotation: np.ndarray, translation: np.ndarray) -> np.ndarray:
    """Build a 4x4 pose from a 3x3 rotation and a translation."""
    out = np.eye(4)
    out[:3, :3] = rotation
    out[:3, 3] = translation
    return out


def invert(t: np.ndarray) -> np.ndarray:
    """Inverse of a rigid 4x4 pose."""
    rotation = t[:3, :3].T
    return pose(rotation, -rotation @ t[:3, 3])


def to_vector(t: np.ndarray) -> np.ndarray:
    """4x4 pose to ``(rotation vector, translation)``."""
    return np.concatenate([Rotation.from_matrix(t[:3, :3]).as_rotvec(), t[:3, 3]])


def from_vector(v: np.ndarray) -> np.ndarray:
    """``(rotation vector, translation)`` to a 4x4 pose."""
    return pose(Rotation.from_rotvec(v[:3]).as_matrix(), v[3:6])


def from_quaternion(xyzw: np.ndarray, translation: np.ndarray) -> np.ndarray:
    """ROS ``(x, y, z, w)`` quaternion plus translation to a 4x4 pose."""
    return pose(Rotation.from_quat(xyzw).as_matrix(), translation)


def to_quaternion(t: np.ndarray) -> np.ndarray:
    """4x4 pose rotation as a ROS ``(x, y, z, w)`` quaternion."""
    return Rotation.from_matrix(t[:3, :3]).as_quat()


def rotation_angle_deg(a: np.ndarray, b: np.ndarray) -> float:
    """Angle of the rotation that takes ``a``'s rotation to ``b``'s, in degrees."""
    delta = a[:3, :3].T @ b[:3, :3]
    cos = np.clip((np.trace(delta) - 1.0) / 2.0, -1.0, 1.0)
    return float(np.degrees(np.arccos(cos)))


def translation_error(a: np.ndarray, b: np.ndarray) -> float:
    """Distance between the translations of two poses."""
    return float(np.linalg.norm(a[:3, 3] - b[:3, 3]))


def frame_from_normal(normal: np.ndarray, hint: np.ndarray | None = None) -> np.ndarray:
    """A rotation whose z axis is ``normal``; x follows ``hint`` projected onto the plane."""
    z = normal / np.linalg.norm(normal)
    hint = np.array([1.0, 0.0, 0.0]) if hint is None else hint
    x = hint - np.dot(hint, z) * z
    if np.linalg.norm(x) < 1e-6:
        x = np.array([0.0, 1.0, 0.0]) - z[1] * z
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.column_stack([x, y, z])


def orient_toward_origin(centre: np.ndarray, normal: np.ndarray) -> np.ndarray:
    """Flip ``normal`` so it points from the board toward the observing sensor."""
    return -normal if np.dot(normal, centre) > 0.0 else normal


def kabsch(
    source: np.ndarray, target: np.ndarray, weights: np.ndarray | None = None
) -> np.ndarray:
    """Pose ``T`` minimising ``sum w |target - T source|^2`` (rows are points)."""
    w = np.ones(len(source)) if weights is None else np.asarray(weights, dtype=float)
    w = w / w.sum()
    mu_s = (w[:, None] * source).sum(axis=0)
    mu_t = (w[:, None] * target).sum(axis=0)
    cov = ((target - mu_t) * w[:, None]).T @ (source - mu_s)
    u, _, vt = np.linalg.svd(cov)
    d = np.sign(np.linalg.det(u @ vt))
    rotation = u @ np.diag([1.0, 1.0, d]) @ vt
    return pose(rotation, mu_t - rotation @ mu_s)


def transform_points(t: np.ndarray, points: np.ndarray) -> np.ndarray:
    """Apply a 4x4 pose to rows of 3D points."""
    return points @ t[:3, :3].T + t[:3, 3]


def skew(v: np.ndarray) -> np.ndarray:
    """Cross-product matrix: ``skew(a) @ b == np.cross(a, b)``."""
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])
