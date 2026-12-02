import numpy as np
import pytest

from kinesis import protocol as P
from kinesis import quat as Q
from kinesis import sim as S
from kinesis.calibration import calibrate_node
from kinesis.fusion import Madgwick, Mahony, initial_from_accel, run_filter
from kinesis.pipeline import errors_deg, fuse_all, rmse, segments_from_sensors

rng = np.random.default_rng(0)


def rand_q(n=None):
    q = rng.normal(size=(4,) if n is None else (n, 4))
    return Q.normalize(q)


def test_quat_roundtrips():
    q = rand_q(50)
    assert np.allclose(Q.mul(q, Q.conj(q)), np.tile(Q.IDENTITY, (50, 1)), atol=1e-12)
    assert np.allclose(np.abs(np.sum(Q.from_rotvec(Q.to_rotvec(q)) * q, -1)), 1, atol=1e-9)
    eul = Q.to_euler_zyx(q)
    assert np.allclose(Q.angle_between(Q.from_euler_zyx(*eul.T), q), 0, atol=1e-6)
    v = rng.normal(size=(50, 3))
    assert np.allclose(Q.rotate(q, v), np.einsum("nij,nj->ni", Q.to_matrix(q), v))


def test_yaw_part_is_vertical_twist():
    q = Q.mul(Q.from_axis_angle([0, 0, 1], 0.7), Q.from_axis_angle([1, 0, 0], 0.3))
    y = Q.yaw_part(q)
    assert np.allclose(y, Q.from_axis_angle([0, 0, 1], 0.7), atol=1e-9)


@pytest.mark.parametrize("flt", [Madgwick(beta=0.2), Mahony(kp=2.0)])
def test_filters_converge_to_static_tilt(flt):
    true = Q.from_euler_zyx(0.0, 0.4, -0.3)
    acc = Q.rotate(Q.conj(true), [0, 0, 9.81])
    for _ in range(3000):
        flt.update(np.zeros(3), acc, None, 0.01)
    up_est = Q.rotate(Q.conj(flt.q), [0, 0, 1])
    assert np.degrees(np.arccos(np.clip(np.dot(up_est, acc / 9.81), -1, 1))) < 0.5


def test_initial_from_accel():
    true = Q.from_euler_zyx(0.0, -0.5, 0.2)
    acc = Q.rotate(Q.conj(true), [0, 0, 9.81])
    q0 = initial_from_accel(acc)
    # tilt must be exact (yaw is arbitrary without a magnetometer)
    assert np.allclose(Q.rotate(Q.conj(q0), [0, 0, 1]), acc / 9.81, atol=1e-9)


def test_calibration_recovers_segment_exactly_for_tilted_strap():
    seg = rand_q(20)
    W = Q.from_axis_angle([0, 0, 1], 1.1)              # unknown filter heading
    tilt = Q.from_axis_angle([np.cos(0.4), np.sin(0.4), 0], 0.25)   # pure tilt (swing) strap error
    M = Q.mul(Q.from_axis_angle([0, 0, 1], np.pi), tilt)
    q_ws = Q.mul(Q.mul(W, seg), M)
    q_cal = Q.mul(W, M)
    cal = calibrate_node(q_cal, Q.from_axis_angle([0, 0, 1], np.pi))
    assert np.max(np.degrees(Q.angle_between(cal.apply(q_ws), seg))) < 1e-6


def test_calibration_error_is_second_order_for_general_strap_error():
    seg = rand_q(20)
    W = Q.from_axis_angle([0, 0, 1], -0.6)
    M = Q.from_euler_zyx(0.0, np.radians(12), np.radians(-12))   # 12 deg pitch + roll strap error
    cal = calibrate_node(Q.mul(W, M), Q.IDENTITY)
    err = np.degrees(Q.angle_between(cal.apply(Q.mul(Q.mul(W, seg), M)), seg))
    assert err.max() < 2.5


def test_protocol_quat_roundtrip():
    qs = {i: rand_q() for i in range(6)}
    f = P.decode(P.encode_quat(42, 123456, qs, P.FLAG_CALIBRATE))
    assert f.seq == 42 and f.t_us == 123456 and f.calibrate
    for i, q in qs.items():
        assert np.degrees(Q.angle_between(f.quats[i], q)) < 0.02  # Q14 quantisation


def test_protocol_raw_roundtrip_and_sizes():
    raw = {i: (rng.normal(size=3), rng.normal(size=3)) for i in range(6)}
    pkt = P.encode_raw(1, 2, raw)
    assert len(pkt) == 16 + 6 * 26
    assert len(P.encode_quat(1, 2, {i: Q.IDENTITY for i in range(6)})) == 16 + 6 * 10
    f = P.decode(pkt)
    for i, (a, g) in raw.items():
        assert np.allclose(f.raw[i][0], a, atol=1e-5) and np.allclose(f.raw[i][1], g, atol=1e-5)


def test_protocol_legacy_json():
    f = P.decode(b'{"Spine": [1, 0, 0, 0], "LeftArm": [0.7071, 0.7071, 0, 0]}')
    assert set(f.legacy_keys) == {"Spine", "LeftArm"}


def test_protocol_rejects_garbage():
    with pytest.raises(ValueError):
        P.decode(b"\x00" * 20)


def test_perfect_sensors_track_exactly():
    s = S.simulate(duration=6, noise=S.NoiseModel.perfect())
    est = segments_from_sensors(fuse_all(s, "gyro"), s.cal_index, s.nodes)
    for e in errors_deg(est, s.truth_seg, s.cal_index).values():
        assert e.max() < 0.01


def test_fusion_beats_dead_reckoning_on_noisy_sensors():
    s = S.simulate(duration=30)
    def mean_rmse(method, **kw):
        est = segments_from_sensors(fuse_all(s, method, **kw), s.cal_index, s.nodes)
        return np.mean([rmse(e) for e in errors_deg(est, s.truth_seg, s.cal_index).values()])
    raw = mean_rmse("gyro", still_bias=False)
    mad = mean_rmse("madgwick", beta=0.05)
    mag = mean_rmse("madgwick", beta=0.05, use_mag=True)
    assert mad < raw / 5
    assert mag < 3.0


def test_bvh_export(tmp_path):
    from kinesis.bvh import write_bvh
    s = S.simulate(duration=2, noise=S.NoiseModel.perfect())
    p = tmp_path / "t.bvh"
    write_bvh(str(p), s.nodes, s.truth_seg, s.dt)
    txt = p.read_text().splitlines()
    assert txt[0] == "HIERARCHY"
    i = txt.index("MOTION")
    assert txt[i + 1] == f"Frames: {len(s.t)}"
    cols = len(txt[i + 3].split())
    assert cols == 3 + 3 * len(s.nodes)


def test_bvh_euler_decomposition_roundtrip():
    from kinesis.bvh import _euler_zxy_deg
    q = rand_q(30)
    z, x, y = np.radians(_euler_zxy_deg(q)).T
    r = Q.mul(Q.mul(Q.from_axis_angle([0, 0, 1], z), Q.from_axis_angle([1, 0, 0], x)),
              Q.from_axis_angle([0, 1, 0], y))
    assert np.max(np.degrees(Q.angle_between(r, q))) < 1e-6


def test_live_solver_matches_offline_pipeline():
    from kinesis.cli import LiveSolver, _sim_frames
    solver, last = LiveSolver(), None
    for _, pkt in _sim_frames("raw", 6, 7, 4.0):
        last = solver.step(P.decode(pkt))
    s = S.simulate(duration=4.0)
    for k, q in last.items():
        assert np.degrees(Q.angle_between(q, s.truth_seg[k][-1])) < 5
