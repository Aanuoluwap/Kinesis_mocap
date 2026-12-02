"""Orientation filters for low-cost IMUs.

Implemented from first principles (no MATLAB toolbox needed):

* ``GyroIntegrator`` - naive dead reckoning; the baseline that drifts.
* ``Madgwick``       - gradient-descent filter (Madgwick 2010), 6-DoF and 9-DoF.
* ``Mahony``         - explicit complementary filter (Mahony 2008) with gyro-bias
                       integral term, 6-DoF.

Frames: world is Z-up. Accelerometers measure specific force, so a sensor at
rest reads +g along the world up axis expressed in the sensor frame.
The filter state q is q_ws (world <- sensor).

The same Madgwick update is implemented in C++ in ``firmware/include/madgwick.h``;
``tests/test_firmware_parity.py`` checks the two agree.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from . import quat as Q


def initial_from_accel(acc: np.ndarray, mag: np.ndarray | None = None) -> np.ndarray:
    """Tilt (and optionally heading) from a single accel/mag sample.

    With accel only, yaw is set to zero, i.e. the sensor's own heading becomes the
    reference heading. Calibration later removes this per-sensor yaw offset.
    """
    a = np.asarray(acc, float)
    a = a / np.linalg.norm(a)
    up_s = a  # world up expressed in sensor frame
    # rotation taking sensor-frame 'up_s' onto world z
    z = np.array([0.0, 0.0, 1.0])
    axis = np.cross(up_s, z)
    s = np.linalg.norm(axis)
    c = float(np.dot(up_s, z))
    if s < 1e-9:
        q = Q.IDENTITY.copy() if c > 0 else np.array([0.0, 1.0, 0.0, 0.0])
    else:
        q = Q.from_axis_angle(axis / s, np.arctan2(s, c))
    if mag is not None:
        m_w = Q.rotate(q, mag)
        heading = np.arctan2(m_w[1], m_w[0])  # magnetic north along +X? -> rotate so it is
        q = Q.mul(Q.from_axis_angle([0, 0, 1], -heading), q)
    return Q.normalize(q)


@dataclass
class GyroIntegrator:
    q: np.ndarray = field(default_factory=lambda: Q.IDENTITY.copy())

    def update(self, gyr, acc=None, mag=None, dt=0.01) -> np.ndarray:
        dq = Q.from_rotvec(np.asarray(gyr, float) * dt)
        self.q = Q.normalize(Q.mul(self.q, dq))
        return self.q


@dataclass
class Madgwick:
    """Madgwick gradient-descent AHRS. beta ~ sqrt(3/4) * gyro noise (rad/s)."""

    beta: float = 0.08
    q: np.ndarray = field(default_factory=lambda: Q.IDENTITY.copy())

    def update(self, gyr, acc, mag=None, dt=0.01) -> np.ndarray:
        q0, q1, q2, q3 = self.q
        gx, gy, gz = gyr
        # Rate of change from gyroscope: qdot = 0.5 * q * [0, w]
        qd0 = 0.5 * (-q1 * gx - q2 * gy - q3 * gz)
        qd1 = 0.5 * (q0 * gx + q2 * gz - q3 * gy)
        qd2 = 0.5 * (q0 * gy - q1 * gz + q3 * gx)
        qd3 = 0.5 * (q0 * gz + q1 * gy - q2 * gx)

        a = np.asarray(acc, float)
        an = np.linalg.norm(a)
        if an > 1e-9:
            ax, ay, az = a / an
            if mag is None or np.linalg.norm(mag) < 1e-9:
                # Objective: predicted up (R^T z) minus measured up
                f = np.array([
                    2 * (q1 * q3 - q0 * q2) - ax,
                    2 * (q0 * q1 + q2 * q3) - ay,
                    2 * (0.5 - q1 * q1 - q2 * q2) - az,
                ])
                J = np.array([
                    [-2 * q2, 2 * q3, -2 * q0, 2 * q1],
                    [2 * q1, 2 * q0, 2 * q3, 2 * q2],
                    [0.0, -4 * q1, -4 * q2, 0.0],
                ])
            else:
                m = np.asarray(mag, float)
                mx, my, mz = m / np.linalg.norm(m)
                # Earth field reference in world frame (horizontal component on +X)
                h = Q.rotate(self.q, [mx, my, mz])
                bx = np.hypot(h[0], h[1])
                bz = h[2]
                f = np.array([
                    2 * (q1 * q3 - q0 * q2) - ax,
                    2 * (q0 * q1 + q2 * q3) - ay,
                    2 * (0.5 - q1 * q1 - q2 * q2) - az,
                    2 * bx * (0.5 - q2 * q2 - q3 * q3) + 2 * bz * (q1 * q3 - q0 * q2) - mx,
                    2 * bx * (q1 * q2 - q0 * q3) + 2 * bz * (q0 * q1 + q2 * q3) - my,
                    2 * bx * (q0 * q2 + q1 * q3) + 2 * bz * (0.5 - q1 * q1 - q2 * q2) - mz,
                ])
                J = np.array([
                    [-2 * q2, 2 * q3, -2 * q0, 2 * q1],
                    [2 * q1, 2 * q0, 2 * q3, 2 * q2],
                    [0.0, -4 * q1, -4 * q2, 0.0],
                    [-2 * bz * q2, 2 * bz * q3, -4 * bx * q2 - 2 * bz * q0, -4 * bx * q3 + 2 * bz * q1],
                    [-2 * bx * q3 + 2 * bz * q1, 2 * bx * q2 + 2 * bz * q0, 2 * bx * q1 + 2 * bz * q3, -2 * bx * q0 + 2 * bz * q2],
                    [2 * bx * q2, 2 * bx * q3 - 4 * bz * q1, 2 * bx * q0 - 4 * bz * q2, 2 * bx * q1],
                ])
            step = J.T @ f
            n = np.linalg.norm(step)
            if n > 1e-12:
                step /= n
                qd0 -= self.beta * step[0]
                qd1 -= self.beta * step[1]
                qd2 -= self.beta * step[2]
                qd3 -= self.beta * step[3]

        q = np.array([q0 + qd0 * dt, q1 + qd1 * dt, q2 + qd2 * dt, q3 + qd3 * dt])
        self.q = q / np.linalg.norm(q)
        return self.q


@dataclass
class Mahony:
    """Mahony explicit complementary filter with bias integral (6-DoF)."""

    kp: float = 1.0
    ki: float = 0.05
    q: np.ndarray = field(default_factory=lambda: Q.IDENTITY.copy())
    bias: np.ndarray = field(default_factory=lambda: np.zeros(3))

    def update(self, gyr, acc, mag=None, dt=0.01) -> np.ndarray:
        g = np.asarray(gyr, float)
        a = np.asarray(acc, float)
        an = np.linalg.norm(a)
        if an > 1e-9:
            up_meas = a / an
            up_est = Q.rotate(Q.conj(self.q), [0.0, 0.0, 1.0])
            e = np.cross(up_meas, up_est)
            self.bias += self.ki * e * dt  # integral term absorbs gyro bias
            g = g + self.kp * e
        g = g + self.bias
        self.q = Q.normalize(Q.mul(self.q, Q.from_rotvec(g * dt)))
        return self.q


class VQF:
    """Laidig & Seel's VQF (Information Fusion 2023) via the `vqf` package (MIT).

    Same convention as the other filters: returns q_ws, world Z up.
    Online gyro-bias estimation (rest + motion) and magnetic disturbance
    rejection are on by default. ``use_mag`` picks the 9-D output.
    The firmware runs the same C++ code (firmware/lib/vqf).
    """

    def __init__(self, dt: float = 0.01, use_mag: bool = False, **params):
        try:
            import vqf as _vqf
        except ImportError as e:  # pragma: no cover
            raise ImportError("VQF needs the 'vqf' package: pip install vqf") from e
        self._f = _vqf.VQF(dt, **params)
        self.use_mag = use_mag
        self.q = Q.IDENTITY.copy()

    def update(self, gyr, acc, mag=None, dt=None) -> np.ndarray:
        g = np.ascontiguousarray(gyr, dtype=float)
        a = np.ascontiguousarray(acc, dtype=float)
        if mag is not None and self.use_mag:
            self._f.update(g, a, np.ascontiguousarray(mag, dtype=float))
            self.q = np.asarray(self._f.getQuat9D(), float)
        else:
            self._f.update(g, a)
            self.q = np.asarray(self._f.getQuat6D(), float)
        return self.q

    @property
    def bias(self) -> np.ndarray:
        return np.asarray(self._f.getBiasEstimate()[0], float)


FILTERS = {"gyro": GyroIntegrator, "madgwick": Madgwick, "mahony": Mahony, "vqf": VQF}


def run_filter(name: str, gyr: np.ndarray, acc: np.ndarray, dt: float,
               mag: np.ndarray | None = None, init: str = "accel", **kw) -> np.ndarray:
    """Run a filter over a whole (N,3) recording, returns (N,4) q_ws."""
    if name == "vqf":
        import vqf as _vqf
        f = _vqf.VQF(dt, **{k: v for k, v in kw.items() if k != "use_mag"})
        g = np.ascontiguousarray(gyr, dtype=float)
        a = np.ascontiguousarray(acc, dtype=float)
        if mag is not None:
            return np.asarray(f.updateBatch(g, a, np.ascontiguousarray(mag, dtype=float))["quat9D"])
        return np.asarray(f.updateBatch(g, a)["quat6D"])
    f = FILTERS[name](**kw)
    if init == "accel":
        f.q = initial_from_accel(acc[0], None if mag is None else mag[0])
    out = np.empty((len(gyr), 4))
    for i in range(len(gyr)):
        out[i] = f.update(gyr[i], acc[i], None if mag is None else mag[i], dt)
    return out
