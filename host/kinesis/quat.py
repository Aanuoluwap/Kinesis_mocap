"""Minimal quaternion maths (numpy), scalar-first: q = [w, x, y, z].

Convention used everywhere in Kinesis:
    q_ab rotates vectors from frame b into frame a:  v_a = q_ab * v_b * q_ab^-1
So q_ws ("world <- sensor") is the orientation of the sensor in the world.
All functions accept a single quaternion (shape (4,)) or a stack (shape (N, 4)).
"""
from __future__ import annotations

import numpy as np

IDENTITY = np.array([1.0, 0.0, 0.0, 0.0])


def normalize(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=float)
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


def conj(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=float)
    return q * np.array([1.0, -1.0, -1.0, -1.0])


inv = conj  # for unit quaternions


def mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Hamilton product a*b (broadcasts over leading dims)."""
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    aw, ax, ay, az = np.moveaxis(a, -1, 0)
    bw, bx, by, bz = np.moveaxis(b, -1, 0)
    return np.stack(
        [
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        ],
        axis=-1,
    )


def rotate(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Rotate vector(s) v by q:  q * v * q^-1."""
    v = np.asarray(v, dtype=float)
    vq = np.concatenate([np.zeros(v.shape[:-1] + (1,)), v], axis=-1)
    return mul(mul(q, vq), conj(q))[..., 1:]


def from_axis_angle(axis, angle) -> np.ndarray:
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis, axis=-1, keepdims=True)
    angle = np.asarray(angle, dtype=float)[..., None]
    return np.concatenate([np.cos(angle / 2), axis * np.sin(angle / 2)], axis=-1)


def from_rotvec(rv: np.ndarray) -> np.ndarray:
    rv = np.asarray(rv, dtype=float)
    ang = np.linalg.norm(rv, axis=-1, keepdims=True)
    small = ang < 1e-12
    safe = np.where(small, 1.0, ang)
    xyz = np.where(small, rv / 2, rv / safe * np.sin(ang / 2))
    return np.concatenate([np.cos(ang / 2), xyz], axis=-1)


def to_rotvec(q: np.ndarray) -> np.ndarray:
    q = normalize(q)
    q = np.where(q[..., :1] < 0, -q, q)
    s = np.linalg.norm(q[..., 1:], axis=-1, keepdims=True)
    ang = 2 * np.arctan2(s, q[..., :1])
    safe = np.where(s < 1e-12, 1.0, s)
    return np.where(s < 1e-12, 2 * q[..., 1:], q[..., 1:] / safe * ang)


def to_matrix(q: np.ndarray) -> np.ndarray:
    w, x, y, z = np.moveaxis(normalize(q), -1, 0)
    return np.stack(
        [
            np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1),
            np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
            np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1),
        ],
        axis=-2,
    )


def from_euler_zyx(yaw, pitch, roll) -> np.ndarray:
    """Intrinsic Z-Y-X (yaw, pitch, roll), radians."""
    qz = from_axis_angle([0, 0, 1], yaw)
    qy = from_axis_angle([0, 1, 0], pitch)
    qx = from_axis_angle([1, 0, 0], roll)
    return mul(mul(qz, qy), qx)


def to_euler_zyx(q: np.ndarray) -> np.ndarray:
    """Returns [..., (yaw, pitch, roll)] in radians."""
    w, x, y, z = np.moveaxis(normalize(q), -1, 0)
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    return np.stack([yaw, pitch, roll], axis=-1)


def angle_between(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Smallest rotation angle (rad) taking a to b."""
    r = mul(conj(normalize(a)), normalize(b))
    return 2 * np.arctan2(np.linalg.norm(r[..., 1:], axis=-1), np.abs(r[..., 0]))


def yaw_part(q: np.ndarray, axis=(0.0, 0.0, 1.0)) -> np.ndarray:
    """Swing-twist decomposition: the twist of q about `axis` (world vertical by default)."""
    q = normalize(q)
    axis = np.asarray(axis, dtype=float)
    proj = np.sum(q[..., 1:] * axis, axis=-1, keepdims=True) * axis
    t = np.concatenate([q[..., :1], np.broadcast_to(proj, q[..., 1:].shape)], axis=-1)
    n = np.linalg.norm(t, axis=-1, keepdims=True)
    return np.where(n < 1e-12, IDENTITY, t / np.where(n < 1e-12, 1.0, n))


def canonical(q: np.ndarray) -> np.ndarray:
    """Force w >= 0 (q and -q are the same rotation)."""
    q = np.asarray(q, dtype=float)
    return np.where(q[..., :1] < 0, -q, q)


def slerp(a: np.ndarray, b: np.ndarray, t: float) -> np.ndarray:
    a, b = normalize(a), normalize(b)
    d = np.dot(a, b)
    if d < 0:
        b, d = -b, -d
    if d > 0.9995:
        return normalize(a + t * (b - a))
    th = np.arccos(d)
    return (np.sin((1 - t) * th) * a + np.sin(t * th) * b) / np.sin(th)
