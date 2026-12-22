"""Pure numpy quaternion & frame math (convention: wxyz, matching MuJoCo & mjlab)."""

from __future__ import annotations

import numpy as np


def quat_normalize(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=np.float64)
    n = np.linalg.norm(q, axis=-1, keepdims=True)
    return q / np.maximum(n, 1e-12)


def quat_inv(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=np.float64)
    out = q.copy()
    out[..., 1:] = -out[..., 1:]
    return out


def quat_mul(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    q1 = np.asarray(q1, dtype=np.float64)
    q2 = np.asarray(q2, dtype=np.float64)
    w1, x1, y1, z1 = q1[..., 0], q1[..., 1], q1[..., 2], q1[..., 3]
    w2, x2, y2, z2 = q2[..., 0], q2[..., 1], q2[..., 2], q2[..., 3]
    return np.stack(
        (
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ),
        axis=-1,
    )


def quat_apply(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=np.float64)
    v = np.asarray(v, dtype=np.float64)
    xyz = q[..., 1:]
    t = 2.0 * np.cross(xyz, v)
    return v + q[..., :1] * t + np.cross(xyz, t)


def quat_apply_inverse(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    return quat_apply(quat_inv(q), v)


def yaw_quat(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=np.float64)
    yaw = np.arctan2(
        2.0 * (q[..., 0] * q[..., 3] + q[..., 1] * q[..., 2]),
        1.0 - 2.0 * (q[..., 2] * q[..., 2] + q[..., 3] * q[..., 3]),
    )
    half = 0.5 * yaw
    zeros = np.zeros_like(half)
    return np.stack((np.cos(half), zeros, zeros, np.sin(half)), axis=-1)


def heading_from_quat(q: np.ndarray) -> float:
    q = np.asarray(q, dtype=np.float64).reshape(4)
    fwd = quat_apply(q, np.array([1.0, 0.0, 0.0], dtype=np.float64))
    return float(np.arctan2(fwd[1], fwd[0]))


def crawl_heading_quat(q: np.ndarray) -> np.ndarray:
    """Use torso +Z projection; stays continuous across 90-degree pitch."""
    q = np.asarray(q, dtype=np.float64).reshape(4)
    fwd = quat_apply(q, np.array([0.0, 0.0, 1.0], dtype=np.float64))
    yaw = float(np.arctan2(fwd[1], fwd[0]))
    half = 0.5 * yaw
    return np.array([np.cos(half), 0.0, 0.0, np.sin(half)], dtype=np.float64)


def matrix_from_quat(q: np.ndarray) -> np.ndarray:
    q = quat_normalize(q)
    w, x, y, z = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    two_s = 2.0 / np.maximum(np.sum(q * q, axis=-1), 1e-12)
    m = np.empty(q.shape[:-1] + (3, 3), dtype=np.float64)
    m[..., 0, 0] = 1.0 - two_s * (y * y + z * z)
    m[..., 0, 1] = two_s * (x * y - w * z)
    m[..., 0, 2] = two_s * (x * z + w * y)
    m[..., 1, 0] = two_s * (x * y + w * z)
    m[..., 1, 1] = 1.0 - two_s * (x * x + z * z)
    m[..., 1, 2] = two_s * (y * z - w * x)
    m[..., 2, 0] = two_s * (x * z - w * y)
    m[..., 2, 1] = two_s * (y * z + w * x)
    m[..., 2, 2] = 1.0 - two_s * (x * x + y * y)
    return m


def subtract_frame_transforms(
    t01: np.ndarray, q01: np.ndarray, t02: np.ndarray, q02: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    q10 = quat_inv(q01)
    q12 = quat_mul(q10, q02)
    t12 = quat_apply(q10, np.asarray(t02, dtype=np.float64) - np.asarray(t01, dtype=np.float64))
    return t12, q12


def projected_gravity(quat_wxyz: np.ndarray) -> np.ndarray:
    return quat_apply_inverse(quat_wxyz, np.array([0.0, 0.0, -1.0], dtype=np.float64))
