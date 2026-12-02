"""T-pose calibration: sensor orientation -> segment orientation.

Model for node i:

    q_ws_i(t) = W_i * q_wseg_i(t) * M_i

* q_ws    - what the IMU filter reports (its own world <- sensor)
* q_wseg  - what we want: segment rotation since T-pose, in the shared world
* W_i     - offset between the sensor's filter world and the shared world. For a
            6-DoF IMU (no magnetometer) this is an unknown rotation about vertical,
            different for every sensor.
* M_i     - how the sensor is strapped onto the segment.

During the T-pose q_wseg = I, so the reading is q_cal = W_i * M_i.
Using the nominal mount M_nom from the strapping convention:

    W_i = twist_z( q_cal * M_nom^-1 )   (vertical part only)
    M_i = W_i^-1 * q_cal                (exact, absorbs tilt mounting error)

and then  q_wseg = W_i^-1 * q_ws * M_i^-1.  The result is exact at the T-pose, exact
everywhere when the strap error is a pure tilt (swing about a horizontal axis), and
otherwise wrong only by the strap's yaw error plus a second-order term (~1 deg for a
12 deg pitch + 12 deg roll strap error). docs/hardware.md keeps strap yaw small.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from . import quat as Q


@dataclass
class NodeCalibration:
    W: np.ndarray
    M: np.ndarray

    def apply(self, q_ws: np.ndarray) -> np.ndarray:
        return Q.canonical(Q.mul(Q.mul(Q.conj(self.W), q_ws), Q.conj(self.M)))


def calibrate_node(q_cal: np.ndarray, mount_nominal=Q.IDENTITY) -> NodeCalibration:
    q_cal = Q.normalize(q_cal)
    W = Q.yaw_part(Q.mul(q_cal, Q.conj(np.asarray(mount_nominal, float))))
    M = Q.normalize(Q.mul(Q.conj(W), q_cal))
    return NodeCalibration(W=W, M=M)


def calibrate(q_cal_by_key: dict, mounts_by_key: dict) -> dict:
    return {k: calibrate_node(q, mounts_by_key.get(k, Q.IDENTITY)) for k, q in q_cal_by_key.items()}
