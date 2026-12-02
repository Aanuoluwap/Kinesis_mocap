import numpy as np
import pytest

from kinesis import quat as Q
from kinesis.calib import G, fit_accel, fit_mag, fit_mag_ellipsoid, fit_mag_gyro_aided

rng = np.random.default_rng(3)


def rotation_recording(seconds=40.0, dt=0.01):
    """Smooth random tumbling: body rates, orientation and the Earth field in the sensor frame."""
    t = np.arange(0, seconds, dt)
    w = np.column_stack([2.0 * np.sin(0.7 * t + p) + 1.2 * np.sin(1.9 * t + 2 * p) for p in (0.0, 1.3, 2.6)])
    q = np.empty((len(t), 4))
    q[0] = Q.IDENTITY
    for i in range(1, len(t)):
        q[i] = Q.normalize(Q.mul(q[i - 1], Q.from_rotvec(w[i] * dt)))
    m_world = np.array([0.0, np.cos(np.radians(-10)), np.sin(np.radians(-10))])
    m_s = Q.rotate(Q.conj(q), np.broadcast_to(m_world, (len(t), 3)))
    return t, w, m_s


def distortion(misalign_deg=12.0):
    R = Q.to_matrix(Q.from_euler_zyx(*np.radians([misalign_deg, -7.0, 5.0])))
    S = np.diag([1.3, 0.8, 1.1]) + np.array([[0, 0.05, 0.02], [0.05, 0, -0.03], [0.02, -0.03, 0]])
    return 0.45 * S @ R, np.array([0.31, -0.12, 0.55])        # raw = D m + b


def direction_error_deg(cal, raw, m_true):
    m = cal.apply(raw)
    c = np.sum(m * m_true, 1) / (np.linalg.norm(m, axis=1) * np.linalg.norm(m_true, axis=1))
    return np.degrees(np.arccos(np.clip(c, -1, 1)))


def test_gyro_aided_recovers_soft_iron_and_misalignment():
    t, w, m_s = rotation_recording()
    D, b = distortion()
    raw = m_s @ D.T + b + rng.normal(0, 0.003, m_s.shape)
    gyr = w + rng.normal(0, 0.01, w.shape)
    cal = fit_mag_gyro_aided(raw, gyr, 0.01)
    err = direction_error_deg(cal, raw, m_s)
    assert np.median(err) < 1.0 and np.percentile(err, 95) < 2.0
    assert np.allclose(cal.offset, b, atol=0.02)
    assert cal.spread < 0.02


def test_ellipsoid_fixes_iron_but_not_misalignment():
    t, w, m_s = rotation_recording()
    D, b = distortion(misalign_deg=0.0)
    D_sym = 0.45 * np.diag([1.3, 0.8, 1.1])
    raw = m_s @ D_sym.T + b + rng.normal(0, 0.003, m_s.shape)
    cal = fit_mag_ellipsoid(raw)
    assert np.median(direction_error_deg(cal, raw, m_s)) < 1.0
    # with a rotated magnetometer the ellipsoid fit cannot know the rotation
    Dr, _ = distortion(misalign_deg=20.0)
    raw_r = m_s @ Dr.T + b
    assert np.median(direction_error_deg(fit_mag_ellipsoid(raw_r), raw_r, m_s)) > 5.0
    assert np.median(direction_error_deg(fit_mag(raw_r, w, 0.01), raw_r, m_s)) < 1.0


def test_fit_mag_falls_back_without_rotation():
    _, _, m_s = rotation_recording(seconds=10)
    raw = m_s * 0.5 + 0.2
    cal = fit_mag(raw, np.zeros_like(raw), 0.01)      # gyro says "not moving" -> ellipsoid
    assert cal.method == "ellipsoid"


def test_mag_command_format():
    t, w, m_s = rotation_recording(seconds=20)
    cal = fit_mag_ellipsoid(m_s * 0.5 + 0.1)
    parts = cal.command(4).split()
    assert parts[0] == "CALMAG" and parts[1] == "4" and len(parts) == 2 + 12


def test_accel_six_face_fit():
    b_true = np.array([0.25, -0.4, 0.15])
    s_true = np.array([1.02, 0.97, 1.005])
    faces = np.array([[0, 0, G], [0, 0, -G], [G, 0, 0], [-G, 0, 0], [0, G, 0], [0, -G, 0]], float)
    tilt = Q.from_euler_zyx(0.0, np.radians(3), np.radians(-2))     # user's faces are not perfect
    faces = Q.rotate(tilt, faces)
    raw = faces / s_true + b_true + rng.normal(0, 0.005, faces.shape)
    cal = fit_accel(raw)
    assert np.allclose(cal.bias, b_true, atol=0.02) and np.allclose(cal.scale, s_true, atol=0.003)
    assert cal.rms_error < 0.02
    assert cal.command(2).startswith("CALACC 2 ")
    with pytest.raises(ValueError):
        fit_accel(raw[:4])
