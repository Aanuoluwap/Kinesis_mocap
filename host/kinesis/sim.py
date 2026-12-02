"""Digital twin: a scripted upper-body performance seen through cheap IMUs.

Python successor to matlab/Raw_Data_Generator.m and Kinematic_Chain_Simulation.m,
extended to 6 nodes with a realistic error model:

* gyro white noise, constant bias and bias random walk (MPU6050-class)
* accelerometer white noise + the real linear acceleration of the strapped point
  (this is what makes "just use the accelerometer" fail during fast moves)
* magnetometer noise (optional 9-DoF path)
* per-sensor strapping misalignment, so calibration has real work to do

Choreography (14 s @ 100 Hz): T-pose hold (calibrate at 1.0 s) -> left arm drops
to side -> right arm raises and waves -> torso twist + head look-around + nod ->
back to T-pose.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from . import quat as Q
from .skeleton import Node, active_nodes

G = 9.81
CAL_TIME = 1.0
PERIOD = 14.0  # choreography length, seconds


def _env(t, t0, t1):
    """Smooth 0->1 ramp between t0 and t1 (smoothstep)."""
    x = np.clip((t - t0) / (t1 - t0), 0.0, 1.0)
    return x * x * (3 - 2 * x)


def _window(t, a, b, c, d):
    """0 -> 1 over [a, b], hold, 1 -> 0 over [c, d]."""
    return _env(t, a, b) * (1.0 - _env(t, c, d))


def choreography(t: np.ndarray, nodes: list[Node]) -> dict[str, np.ndarray]:
    """Ground-truth segment orientations q_wseg (rotation since T-pose), keyed by node."""
    X, Y, Z = [1, 0, 0], [0, 1, 0], [0, 0, 1]
    twist = _window(t, 7.0, 7.8, 11.0, 11.8)

    rel = {
        "Hips": Q.from_axis_angle(Z, np.radians(10) * np.sin(2 * np.pi * 0.25 * (t - 7)) * twist),
        "Chest": Q.mul(
            Q.from_axis_angle(Z, np.radians(30) * np.sin(2 * np.pi * 0.25 * (t - 7)) * twist),
            Q.from_axis_angle(X, np.radians(8) * _window(t, 7.0, 8.0, 11.0, 12.0)),
        ),
        "Head": Q.mul(
            Q.from_axis_angle(Z, np.radians(-35) * np.sin(2 * np.pi * 0.35 * (t - 7.5)) * _window(t, 7.5, 8.2, 10.0, 10.6)),
            Q.from_axis_angle(X, np.radians(25) * (0.5 - 0.5 * np.cos(2 * np.pi * 1.0 * (t - 10.4))) * _window(t, 10.4, 10.6, 12.2, 12.6)),
        ),
        # Left arm: T-pose (+X) down to the side (-Z): +80 deg about +Y, plus a little forward swing
        "LeftUpperArm": Q.mul(
            Q.from_axis_angle(Y, np.radians(80) * _window(t, 1.8, 3.0, 12.2, 13.4)),
            Q.from_axis_angle(Z, np.radians(-15) * np.sin(2 * np.pi * 0.5 * (t - 3)) * _window(t, 3.0, 3.6, 11.5, 12.2)),
        ),
        # Right arm: T-pose (-X) up above the head (+Z): +70 deg about +Y, slightly forward
        "RightUpperArm": Q.mul(
            Q.from_axis_angle(Y, np.radians(70) * _window(t, 2.8, 4.0, 12.0, 13.2)),
            Q.from_axis_angle(Z, np.radians(20) * _window(t, 2.8, 4.0, 12.0, 13.2)),
        ),
        # Forearm: bend elbow up then wave (about the forward axis, -Y)
        "RightForeArm": Q.from_axis_angle(
            [0, -1, 0],
            (np.radians(-60) - np.radians(30) * np.sin(2 * np.pi * 1.6 * (t - 4.5)) * _window(t, 4.5, 4.8, 6.6, 7.0))
            * _window(t, 3.6, 4.5, 12.0, 13.0),
        ),
        "LeftForeArm": Q.from_axis_angle([0, -1, 0], np.radians(-20) * _window(t, 2.0, 3.0, 12.2, 13.4)),
    }

    out: dict[str, np.ndarray] = {}
    for n in nodes:  # nodes are ordered parent-before-child
        r = rel[n.key]
        out[n.key] = Q.canonical(r if n.parent is None or n.parent not in out else Q.mul(out[n.parent], r))
    return out


@dataclass
class NoiseModel:
    gyro_noise: float = 0.010        # rad/s, white (per sample)
    gyro_bias: float = 0.020         # rad/s, constant bias magnitude per axis (+-)
    gyro_bias_walk: float = 0.0005   # rad/s/sqrt(s)
    accel_noise: float = 0.08        # m/s^2, white
    mag_noise: float = 0.02          # (unit field), white
    mount_tilt_deg: float = 12.0     # strapping error, roll/pitch
    mount_yaw_deg: float = 3.0       # strapping error, yaw
    linear_accel: bool = True

    @classmethod
    def perfect(cls):
        return cls(0, 0, 0, 0, 0, 0, 0, False)


@dataclass
class SimResult:
    t: np.ndarray
    dt: float
    nodes: list[Node]
    truth_seg: dict          # key -> (N,4) q_wseg ground truth
    truth_sensor: dict       # key -> (N,4) q_ws (shared world)
    gyr: dict                # key -> (N,3) rad/s
    acc: dict                # key -> (N,3) m/s^2
    mag: dict                # key -> (N,3) unit field
    mounts: dict             # key -> true mount quaternion
    cal_index: int = field(default=0)


def simulate(duration: float = 14.0, rate: float = 100.0, node_count: int = 6,
             noise: NoiseModel | None = None, seed: int = 7) -> SimResult:
    noise = noise or NoiseModel()
    rng = np.random.default_rng(seed)
    dt = 1.0 / rate
    t = np.arange(0.0, duration + 1e-9, dt)
    nodes = active_nodes(node_count)
    seg = choreography(np.mod(t, PERIOD), nodes)  # loops for long benchmark sessions

    # Earth field: Lagos-ish inclination (~ -10 deg), north along +Y of the room
    incl = np.radians(-10.0)
    m_world = np.array([0.0, np.cos(incl), np.sin(incl)])

    truth_sensor, gyr, acc, mag, mounts = {}, {}, {}, {}, {}
    for n in nodes:
        err = Q.from_euler_zyx(
            np.radians(rng.uniform(-1, 1) * noise.mount_yaw_deg),
            np.radians(rng.uniform(-1, 1) * noise.mount_tilt_deg),
            np.radians(rng.uniform(-1, 1) * noise.mount_tilt_deg),
        )
        M = Q.normalize(Q.mul(np.asarray(n.mount), err))
        mounts[n.key] = M
        q = Q.canonical(Q.mul(seg[n.key], M))
        # keep sign continuity
        for i in range(1, len(q)):
            if np.dot(q[i], q[i - 1]) < 0:
                q[i] = -q[i]
        truth_sensor[n.key] = q

        # Gyro: exact body rate over the interval ending at each sample
        dq = Q.mul(Q.conj(q[:-1]), q[1:])
        w = Q.to_rotvec(dq) / dt
        w = np.vstack([w[:1] * 0.0, w])

        # Specific force: R^T (g_up + a_lin). Sensor sits 60% down its segment.
        a_w = np.zeros((len(t), 3))
        if noise.linear_accel:
            r = 0.6 * np.asarray(n.offset if n.parent else (0, 0, 0.1), float)
            r = r if np.linalg.norm(r) > 0 else np.array([0, 0, 0.1])
            p = Q.rotate(seg[n.key], np.broadcast_to(r, (len(t), 3)))
            a_w[1:-1] = (p[2:] - 2 * p[1:-1] + p[:-2]) / dt**2
        f_w = a_w + np.array([0.0, 0.0, G])
        a_s = Q.rotate(Q.conj(q), f_w)
        m_s = Q.rotate(Q.conj(q), np.broadcast_to(m_world, (len(t), 3)))

        bias = rng.uniform(-1, 1, 3) * noise.gyro_bias
        walk = np.cumsum(rng.normal(0, noise.gyro_bias_walk * np.sqrt(dt), (len(t), 3)), axis=0)
        gyr[n.key] = w + bias + walk + rng.normal(0, noise.gyro_noise, (len(t), 3))
        acc[n.key] = a_s + rng.normal(0, noise.accel_noise, (len(t), 3))
        mag[n.key] = m_s + rng.normal(0, noise.mag_noise, (len(t), 3))

    return SimResult(t=t, dt=dt, nodes=nodes, truth_seg=seg, truth_sensor=truth_sensor,
                     gyr=gyr, acc=acc, mag=mag, mounts=mounts,
                     cal_index=int(round(CAL_TIME * rate)))
