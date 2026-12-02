"""Hardware validation: IMU orientation vs. an ArUco marker filmed by a phone.

Setup (docs/validation.md): print an ArUco marker (DICT_4X4_50, id 0), glue it
to a rigid plate together with one Kinesis node, film the plate with a phone
on a tripod while `kinesis listen --record-sensors take.csv` records the suit.
Then:

    kinesis validate --video clip.mp4 --take take.csv --node 0 --marker-size 0.05

Pipeline
1. Marker pose per video frame (OpenCV ArUco + solvePnP) -> q_cam<-marker(t).
2. Time sync: cross-correlate angular speed |w| from both streams (video and
   suit clocks are unrelated), giving the lag to sub-frame accuracy.
3. Frame alignment (on the first 20 s): q_cm(t) = A * q_ws(t + lag) * B, two unknown constant
   rotations (camera<-IMU world, sensor<-marker), solved by alternating
   quaternion averaging.
4. Error = angle between q_cm and A q_ws B over time; drift = slope of a line
   fit (deg/min). With a 6-DoF IMU the heading drift shows up here directly.
"""
from __future__ import annotations

import json
import os
from dataclasses import asdict, dataclass

import numpy as np

from . import quat as Q
from .io import read_take

ARUCO_DICT = "DICT_4X4_50"


# --------------------------------------------------------------------- video side
def camera_matrix(width: int, height: int, hfov_deg: float) -> np.ndarray:
    f = width / (2 * np.tan(np.radians(hfov_deg) / 2))
    return np.array([[f, 0, width / 2], [0, f, height / 2], [0, 0, 1.0]])


def _rotmat_to_quat(R: np.ndarray) -> np.ndarray:
    tr = np.trace(R)
    if tr > 0:
        s = 2 * np.sqrt(tr + 1)
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2 * np.sqrt(1 + R[i, i] - R[j, j] - R[k, k])
        q = [0.0] * 4
        q[0] = (R[k, j] - R[j, k]) / s
        q[1 + i] = 0.25 * s
        q[1 + j] = (R[j, i] + R[i, j]) / s
        q[1 + k] = (R[k, i] + R[i, k]) / s
    return Q.canonical(Q.normalize(np.array(q)))


def marker_poses(video: str, marker_size: float, K: np.ndarray | None = None, dist: np.ndarray | None = None,
                 hfov_deg: float = 70.0, marker_id: int = 0):
    """Returns (t seconds, q_cam<-marker (N,4)) for frames where the marker was found."""
    import cv2

    cap = cv2.VideoCapture(video)
    if not cap.isOpened():
        raise FileNotFoundError(video)
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    K = camera_matrix(w, h, hfov_deg) if K is None else K
    dist = np.zeros(5) if dist is None else dist
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, ARUCO_DICT)),
                                  cv2.aruco.DetectorParameters())
    half = marker_size / 2
    obj = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]], np.float32)
    ts, qs, i = [], [], 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        corners, ids, _ = det.detectMarkers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        if ids is not None:
            for c, mid in zip(corners, ids.ravel()):
                if mid != marker_id:
                    continue
                ok, rvec, _tvec = cv2.solvePnP(obj, c.reshape(4, 2).astype(np.float32), K, dist,
                                               flags=cv2.SOLVEPNP_IPPE_SQUARE)
                if ok:
                    R, _ = cv2.Rodrigues(rvec)
                    ts.append(i / fps)
                    qs.append(_rotmat_to_quat(R))
        i += 1
    cap.release()
    if not qs:
        raise RuntimeError("marker not found in the video")
    q = np.array(qs)
    for k in range(1, len(q)):
        if np.dot(q[k], q[k - 1]) < 0:
            q[k] = -q[k]
    return np.array(ts), q


# ----------------------------------------------------------------------- alignment
def _angular_speed(t: np.ndarray, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    dq = Q.mul(Q.conj(q[:-1]), q[1:])
    w = np.linalg.norm(Q.to_rotvec(dq), axis=1) / np.diff(t)
    return (t[1:] + t[:-1]) / 2, w


def _resample_quat(t_src, q_src, t_dst):
    """Piecewise slerp (vectorised normalised lerp is enough at these rates)."""
    idx = np.clip(np.searchsorted(t_src, t_dst) - 1, 0, len(t_src) - 2)
    u = ((t_dst - t_src[idx]) / (t_src[idx + 1] - t_src[idx]))[:, None]
    a, b = q_src[idx], q_src[idx + 1]
    b = np.where(np.sum(a * b, axis=1, keepdims=True) < 0, -b, b)
    return Q.normalize((1 - u) * a + u * b)


def estimate_lag(t_v, q_v, t_i, q_i, max_lag: float = 10.0, rate: float = 100.0) -> float:
    """Seconds to ADD to video time to get IMU time."""
    tv, wv = _angular_speed(t_v, q_v)
    ti, wi = _angular_speed(t_i, q_i)
    g = np.arange(min(tv[0], ti[0]) - max_lag, max(tv[-1], ti[-1]) + max_lag, 1 / rate)
    sv = np.interp(g, tv, wv, left=0, right=0)
    si = np.interp(g, ti, wi, left=0, right=0)
    sv, si = sv - sv.mean(), si - si.mean()
    n = int(max_lag * rate)
    lags = np.arange(-n, n + 1)
    corr = np.array([np.dot(sv[max(0, -k):len(sv) - max(0, k)], si[max(0, k):len(si) - max(0, -k)]) for k in lags])
    k = int(np.argmax(corr))
    if 0 < k < len(lags) - 1:     # parabolic refinement
        y0, y1, y2 = corr[k - 1:k + 2]
        d = 0.5 * (y0 - y2) / (y0 - 2 * y1 + y2) if (y0 - 2 * y1 + y2) != 0 else 0.0
    else:
        d = 0.0
    return float((lags[k] + d) / rate)


def _quat_mean(qs: np.ndarray) -> np.ndarray:
    w, v = np.linalg.eigh(qs.T @ qs)
    return Q.canonical(v[:, -1])


def solve_alignment(q_cm: np.ndarray, q_ws: np.ndarray, iters: int = 30):
    """q_cm ~ A q_ws B  ->  (A, B)."""
    A = Q.normalize(Q.mul(q_cm[0], Q.conj(q_ws[0])))
    B = Q.IDENTITY.copy()
    for _ in range(iters):
        B = _quat_mean(Q.mul(Q.conj(Q.mul(A, q_ws)), q_cm))
        A = _quat_mean(Q.mul(q_cm, Q.conj(Q.mul(q_ws, B))))
    return A, B


@dataclass
class ValidationResult:
    lag_s: float
    frames: int
    duration_s: float
    rmse_deg: float
    median_deg: float
    p95_deg: float
    drift_deg_per_min: float


def _aligned_error(t_v, q_v, t_i, q_i, lag, align_seconds, iters=30):
    tt = t_v + lag
    keep = (tt >= t_i[0]) & (tt <= t_i[-1])
    tt, qv = tt[keep], q_v[keep]
    qi = _resample_quat(t_i, q_i, tt)
    sel = slice(None) if align_seconds is None else (tt - tt[0]) <= align_seconds
    A, B = solve_alignment(qv[sel], qi[sel], iters)
    err = np.degrees(Q.angle_between(Q.mul(Q.mul(A, qi), B), qv))
    return tt, err, sel


def refine_lag(t_v, q_v, t_i, q_i, lag0, align_seconds=5.0, span=0.1, step=0.002):
    """Fine lag search: minimise the aligned orientation error over the alignment window."""
    best, best_e = lag0, np.inf
    for lag in np.arange(lag0 - span, lag0 + span + step / 2, step):
        _, err, sel = _aligned_error(t_v, q_v, t_i, q_i, lag, align_seconds, iters=30)
        e = float(np.mean(err[sel] ** 2))
        if e < best_e:
            best, best_e = float(lag), e
    return best


def compare(t_v, q_v, t_i, q_i, align_seconds: float | None = 20.0):
    """Align on the first `align_seconds` (None = whole take), then measure error over all of it."""
    lag = refine_lag(t_v, q_v, t_i, q_i, estimate_lag(t_v, q_v, t_i, q_i), align_seconds or 20.0)
    tt = t_v + lag
    keep = (tt >= t_i[0]) & (tt <= t_i[-1])
    tt, qv = tt[keep], q_v[keep]
    qi = _resample_quat(t_i, q_i, tt)
    sel = slice(None) if align_seconds is None else (tt - tt[0]) <= align_seconds
    A, B = solve_alignment(qv[sel], qi[sel])
    pred = Q.mul(Q.mul(A, qi), B)
    err = np.degrees(Q.angle_between(pred, qv))
    slope = np.polyfit((tt - tt[0]) / 60.0, err, 1)[0] if len(tt) > 2 else 0.0
    res = ValidationResult(lag, int(len(tt)), float(tt[-1] - tt[0]), float(np.sqrt(np.mean(err**2))),
                           float(np.median(err)), float(np.percentile(err, 95)), float(slope))
    return res, tt - tt[0], err


def run_validation(video, take, node, marker_size, fov, out, calib=None):
    K = dist = None
    if calib:
        d = np.load(calib)
        K, dist = d["K"], d["dist"]
    t_v, q_v = marker_poses(video, marker_size, K, dist, fov)
    t_i, seg = read_take(take)
    key = node if node in seg else list(seg)[int(node)]
    res, t, err = compare(t_v, q_v, t_i, seg[key])
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "summary.json"), "w") as fh:
        json.dump({"node": key, **asdict(res)}, fh, indent=2)
    np.savetxt(os.path.join(out, "error.csv"), np.column_stack([t, err]), delimiter=",",
               header="t_s,error_deg", comments="", fmt="%.4f")
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(10, 4), dpi=150)
        ax.plot(t, err, color="#257de0", lw=1.4)
        ax.set_title(f"Measured orientation error, node {key}: RMSE {res.rmse_deg:.1f} deg, "
                     f"drift {res.drift_deg_per_min:.1f} deg/min", loc="left", fontsize=11)
        ax.set_xlabel("time (s)")
        ax.set_ylabel("error vs. marker (deg)")
        ax.grid(True, color="#e6e6e6")
        for s_ in ("top", "right"):
            ax.spines[s_].set_visible(False)
        fig.tight_layout()
        fig.savefig(os.path.join(out, "error.png"))
        plt.close(fig)
    except ImportError:
        pass
    print(json.dumps({"node": key, **asdict(res)}, indent=2))
    return res
