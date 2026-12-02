import numpy as np
import pytest

from kinesis import quat as Q
from kinesis.validate import _rotmat_to_quat, compare, marker_poses

rng = np.random.default_rng(9)


def wobble(t):
    """Smooth hand-held motion: up to ~40 deg about each axis."""
    return Q.normalize(Q.mul(Q.mul(
        Q.from_axis_angle([0, 0, 1], 0.6 * np.sin(0.9 * t)),
        Q.from_axis_angle([0, 1, 0], 0.4 * np.sin(1.7 * t + 1))),
        Q.from_axis_angle([1, 0, 0], 0.5 * np.sin(1.3 * t + 2))))


def test_rotmat_to_quat_roundtrip():
    q = Q.canonical(Q.normalize(rng.normal(size=(50, 4))))
    for qi in q:
        assert np.degrees(Q.angle_between(_rotmat_to_quat(Q.to_matrix(qi)), qi)) < 1e-6


@pytest.mark.parametrize("drift_deg_min", [0.0, 6.0])
def test_compare_recovers_lag_alignment_and_drift(drift_deg_min):
    t_i = np.arange(0, 90, 0.01)
    q_true = wobble(t_i)
    yaw = Q.from_axis_angle([0, 0, 1], np.radians(drift_deg_min) * t_i / 60)
    q_imu = Q.mul(yaw, q_true)                          # IMU heading drifts
    A = Q.normalize(rng.normal(size=4))
    B = Q.normalize(rng.normal(size=4))
    lag = 3.217
    t_v = np.arange(0, 80, 1 / 30)
    q_v = Q.mul(Q.mul(A, wobble(t_v + lag)), B)
    q_v = Q.mul(q_v, Q.from_rotvec(rng.normal(0, np.radians(0.3), (len(t_v), 3))))   # marker jitter
    res, t, err = compare(t_v, q_v, t_i, q_imu)
    assert abs(res.lag_s - lag) < 0.01
    assert res.frames > 2000
    if drift_deg_min == 0:
        assert res.rmse_deg < 1.0 and abs(res.drift_deg_per_min) < 0.3
    else:
        assert abs(res.drift_deg_per_min - drift_deg_min) < 1.5


def test_marker_pose_from_rendered_video(tmp_path):
    cv2 = pytest.importorskip("cv2")
    W, H, f = 1280, 720, 900.0
    K = np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1]])
    side = 0.08
    marker = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 0, 400)
    pad = 60
    img = cv2.copyMakeBorder(marker, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)
    s = img.shape[0]
    h = side / 2 * s / 400                                    # half side of marker + white border
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
    src = np.array([[0, 0], [s, 0], [s, s], [0, s]], np.float32)
    path = str(tmp_path / "clip.mp4")
    vw = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"mp4v"), 30, (W, H))
    truth = []
    face_cam = Q.from_axis_angle([1, 0, 0], np.pi)            # marker normal towards the camera
    for i in range(60):
        q = Q.mul(Q.mul(Q.from_axis_angle([0, 1, 0], 0.4 * np.sin(i / 9)),
                        Q.from_axis_angle([1, 0, 0], 0.3 * np.cos(i / 7))), face_cam)
        R = Q.to_matrix(q)
        rvec, _ = cv2.Rodrigues(R)
        pts, _ = cv2.projectPoints(obj, rvec, np.array([0.02, -0.01, 0.45]), K, np.zeros(5))
        Hm = cv2.getPerspectiveTransform(src, pts.reshape(4, 2).astype(np.float32))
        frame = cv2.warpPerspective(img, Hm, (W, H), borderValue=110)
        vw.write(cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR))
        truth.append(Q.canonical(q))
    vw.release()
    t, q = marker_poses(path, side, K=K)
    assert len(t) >= 55
    idx = np.round(t * 30).astype(int)
    err = np.degrees(Q.angle_between(q, np.array(truth)[idx]))
    assert np.median(err) < 1.5 and err.max() < 5.0
