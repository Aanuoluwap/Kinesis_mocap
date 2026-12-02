"""Sensor calibration maths: accelerometer six-face fit, magnetometer fits.

All fits are pure NumPy and run on recordings streamed from the suit in RAW
(accelerometer) or RAW9 (magnetometer) mode; `kinesis calibrate` sends the
results back with the CALACC / CALMAG commands. Device convention:

    accelerometer   a_cal = s * (a_raw - b)          per-axis bias b, scale s
    magnetometer    m_cal = A @ (m_raw - b)          3x3 A, offset b

Magnetometer, two methods:

* ``fit_mag_ellipsoid``: classic hard/soft-iron fit (quadric through the
  samples). A is symmetric, so it cannot fix a rotation between the
  magnetometer and the IMU axes.
* ``fit_mag_gyro_aided``: uses the gyroscope as well. In the sensor frame the
  Earth field obeys dm/dt = -w x m, so the calibrated field must satisfy

      A dm_raw/dt + w x (A m_raw - c) = 0,      c = A b,

  which is linear and homogeneous in (A, c): one SVD gives offset, scale,
  soft iron AND the magnetometer-to-gyro misalignment. This is what lets a
  separate magnetometer board (e.g. a GY-271 stacked on the IMU) be used
  without caring how it is rotated.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

G = 9.80665


# ------------------------------------------------------------------ accelerometer
@dataclass
class AccelCal:
    bias: np.ndarray
    scale: np.ndarray
    rms_error: float          # m/s^2, |calibrated| - g over the poses

    def apply(self, a: np.ndarray) -> np.ndarray:
        return self.scale * (np.asarray(a, float) - self.bias)

    def command(self, node: int) -> str:
        v = [*self.bias, *self.scale]
        return f"CALACC {node} " + " ".join(f"{x:.6f}" for x in v)


def fit_accel(pose_means: np.ndarray, g: float = G, iters: int = 50) -> AccelCal:
    """Per-axis bias + scale from >= 6 static poses (ideally the six faces).

    Gauss-Newton on r_i = |s * (a_i - b)| - g, started from the min/max of each axis.
    """
    a = np.asarray(pose_means, float)
    if len(a) < 6:
        raise ValueError("need at least 6 static poses")
    hi, lo = a.max(axis=0), a.min(axis=0)
    b = (hi + lo) / 2
    s = 2 * g / np.where(hi - lo > 1e-6, hi - lo, 1.0)
    for _ in range(iters):
        d = a - b
        v = s * d
        n = np.linalg.norm(v, axis=1)
        r = n - g
        # dr/db = -(s^2 * d)/n ; dr/ds = (s * d^2)/n
        J = np.hstack([-(s * v) / n[:, None], (v * d) / n[:, None]])
        step, *_ = np.linalg.lstsq(J, -r, rcond=None)
        b, s = b + step[:3], s + step[3:]
        if np.linalg.norm(step) < 1e-10:
            break
    res = np.linalg.norm(s * (a - b), axis=1) - g
    return AccelCal(bias=b, scale=s, rms_error=float(np.sqrt(np.mean(res**2))))


def face_instructions() -> list[str]:
    return ["+Z up (flat, label up)", "-Z up (flat, upside down)", "+X up (on its edge)",
            "-X up", "+Y up", "-Y up"]


# ------------------------------------------------------------------- magnetometer
@dataclass
class MagCal:
    offset: np.ndarray        # b
    matrix: np.ndarray        # A
    method: str
    spread: float             # std of |m_cal| (unit field => 0 is perfect)

    def apply(self, m: np.ndarray) -> np.ndarray:
        return (np.asarray(m, float) - self.offset) @ self.matrix.T

    def command(self, node: int) -> str:
        v = [*self.offset, *self.matrix.reshape(-1)]
        return f"CALMAG {node} " + " ".join(f"{x:.7g}" for x in v)


def _spread(A, b, m):
    n = np.linalg.norm((m - b) @ A.T, axis=1)
    return float(np.std(n) / np.mean(n))


def fit_mag_ellipsoid(m: np.ndarray) -> MagCal:
    """Hard + soft iron from an ellipsoid fit; output field has unit magnitude."""
    m = np.asarray(m, float)
    x, y, z = m.T
    D = np.column_stack([x * x, y * y, z * z, 2 * x * y, 2 * x * z, 2 * y * z, 2 * x, 2 * y, 2 * z, np.ones_like(x)])
    _, _, vt = np.linalg.svd(D, full_matrices=False)
    p = vt[-1]
    M = np.array([[p[0], p[3], p[4]], [p[3], p[1], p[5]], [p[4], p[5], p[2]]])
    nvec, d = p[6:9], p[9]
    if np.linalg.det(M) < 0:
        M, nvec, d = -M, -nvec, -d
    b = -np.linalg.solve(M, nvec)
    k = b @ M @ b - d
    if k <= 0:
        raise ValueError("ellipsoid fit failed: rotate the sensor through more orientations")
    w, V = np.linalg.eigh(M / k)
    if np.any(w <= 0):
        raise ValueError("ellipsoid fit failed: not an ellipsoid")
    A = V @ np.diag(np.sqrt(w)) @ V.T
    return MagCal(offset=b, matrix=A, method="ellipsoid", spread=_spread(A, b, m))


def _smooth(x: np.ndarray, k: int) -> np.ndarray:
    if k <= 1:
        return x
    ker = np.ones(k) / k
    return np.column_stack([np.convolve(x[:, i], ker, mode="same") for i in range(x.shape[1])])


def _skew(w):
    wx, wy, wz = w[..., 0], w[..., 1], w[..., 2]
    z = np.zeros_like(wx)
    return np.stack([np.stack([z, -wz, wy], -1), np.stack([wz, z, -wx], -1), np.stack([-wy, wx, z], -1)], -2)


def fit_mag_gyro_aided(m: np.ndarray, gyr: np.ndarray, dt: float, smooth: int = 5,
                       min_rate: float = 0.3) -> MagCal:
    """Offset, soft iron and mag-to-gyro alignment from a rotation recording.

    m: (N,3) raw magnetometer, gyr: (N,3) rad/s (bias removed), sampled every dt.
    Samples rotating slower than ``min_rate`` rad/s carry no information and are dropped.
    """
    m = _smooth(np.asarray(m, float), smooth)
    w = _smooth(np.asarray(gyr, float), smooth)
    mdot = np.zeros_like(m)
    mdot[1:-1] = (m[2:] - m[:-2]) / (2 * dt)
    sl = slice(smooth + 1, len(m) - smooth - 1)
    m, w, mdot = m[sl], w[sl], mdot[sl]
    keep = np.linalg.norm(w, axis=1) > min_rate
    m, w, mdot = m[keep], w[keep], mdot[keep]
    if len(m) < 200:
        raise ValueError("not enough rotation in the recording: turn the sensor through all directions")
    # scale columns for conditioning
    ms = np.std(m) or 1.0
    m_, mdot_ = m / ms, mdot / ms
    N = len(m_)
    I = np.eye(3)
    # vec(A) column-major: A @ v = kron(v^T, I) @ vec(A)
    KA = np.einsum("ni,jk->nkij", mdot_, I).reshape(N, 3, 9)           # A mdot
    Wx = _skew(w)                                                          # (N,3,3)
    KW = np.einsum("nab,nbij->naij", Wx, np.einsum("ni,jk->nkij", m_, I).reshape(N, 3, 3, 3)).reshape(N, 3, 9)
    rows = np.concatenate([KA + KW, -Wx], axis=2).reshape(3 * N, 12)
    _, _, vt = np.linalg.svd(rows, full_matrices=False)
    p = vt[-1]
    A = p[:9].reshape(3, 3, order="F") / ms
    c = p[9:]
    if np.linalg.det(A) < 0:
        A, c = -A, -c
    b = np.linalg.solve(A, c)
    # scale so the calibrated field has unit magnitude on average
    A = A / np.mean(np.linalg.norm((np.asarray(m) - b) @ A.T, axis=1))
    return MagCal(offset=b, matrix=A, method="gyro-aided", spread=_spread(A, b, np.asarray(m)))


def fit_mag(m: np.ndarray, gyr: np.ndarray | None, dt: float) -> MagCal:
    """Gyro-aided fit when there is enough rotation, ellipsoid otherwise."""
    if gyr is not None:
        try:
            return fit_mag_gyro_aided(m, gyr, dt)
        except (ValueError, np.linalg.LinAlgError):
            pass
    return fit_mag_ellipsoid(m)
