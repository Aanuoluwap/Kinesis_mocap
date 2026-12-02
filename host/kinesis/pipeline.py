"""End-to-end offline pipeline: raw IMU -> fusion -> calibration -> segment orientations."""
from __future__ import annotations

import numpy as np

from . import quat as Q
from .calibration import calibrate_node
from .fusion import run_filter
from .sim import SimResult


def estimate_gyro_bias(gyr: np.ndarray, rate: float, seconds: float = 0.8) -> np.ndarray:
    """Average the gyro while the wearer stands still (firmware does this at boot)."""
    n = max(1, int(seconds * rate))
    return gyr[:n].mean(axis=0)


def fuse_all(sim: SimResult, method: str = "madgwick", use_mag: bool = False,
             still_bias: bool = True, **kw) -> dict:
    """q_ws per node, each in its own filter world (as real hardware would report)."""
    out = {}
    for n in sim.nodes:
        g = sim.gyr[n.key]
        if still_bias:
            g = g - estimate_gyro_bias(g, 1.0 / sim.dt)
        out[n.key] = run_filter(method, g, sim.acc[n.key], sim.dt,
                                mag=sim.mag[n.key] if use_mag else None, **kw)
    return out


def segments_from_sensors(q_ws: dict, cal_index: int, nodes) -> dict:
    out = {}
    for n in nodes:
        cal = calibrate_node(q_ws[n.key][cal_index], n.mount)
        out[n.key] = cal.apply(q_ws[n.key])
    return out


def errors_deg(est: dict, truth: dict, start: int = 0) -> dict:
    return {k: np.degrees(Q.angle_between(est[k][start:], truth[k][start:])) for k in est}


def rmse(err_deg: np.ndarray) -> float:
    return float(np.sqrt(np.mean(np.square(err_deg))))
