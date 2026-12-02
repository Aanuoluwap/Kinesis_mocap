"""The C++ firmware headers and the Python host must agree (filter maths + wire format)."""
import os
import shutil
import subprocess

import numpy as np
import pytest

from kinesis import protocol as P
from kinesis import quat as Q
from kinesis import sim as S
from kinesis.fusion import run_filter

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
SRC = os.path.join(ROOT, "firmware", "test", "host", "test_host.cpp")
INC = os.path.join(ROOT, "firmware", "include")
VQF_DIR = os.path.join(ROOT, "firmware", "lib", "vqf")
CXX = shutil.which("g++") or shutil.which("clang++")
pytestmark = pytest.mark.skipif(CXX is None, reason="no C++ compiler")


def _build(tmp_path_factory, name, extra=()):
    out = str(tmp_path_factory.mktemp("fw") / name)
    subprocess.run([CXX, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", *extra, f"-I{INC}", f"-I{VQF_DIR}",
                    SRC, os.path.join(VQF_DIR, "vqf.cpp"), "-o", out], check=True)
    return out


@pytest.fixture(scope="module")
def exe(tmp_path_factory):
    return _build(tmp_path_factory, "test_host")


@pytest.fixture(scope="module")
def exe_float(tmp_path_factory):
    """The build the ESP32 runs: VQF in single precision."""
    return _build(tmp_path_factory, "test_host_f32", ["-DVQF_SINGLE_PRECISION"])


def test_firmware_unit_tests(exe):
    r = subprocess.run([exe, "selftest"], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    assert "passed" in r.stdout


def test_madgwick_parity(exe, tmp_path):
    s = S.simulate(duration=14)
    key = "RightForeArm"
    g, a = s.gyr[key], s.acc[key]
    csv = tmp_path / "in.csv"
    np.savetxt(csv, np.hstack([g, a]), delimiter=",", fmt="%.9f")
    out = subprocess.run([exe, "madgwick", str(csv)], capture_output=True, text=True, check=True).stdout
    q_cpp = np.loadtxt(out.splitlines(), delimiter=",")
    q_py = run_filter("madgwick", g, a, 0.01, beta=0.05)
    err = np.degrees(Q.angle_between(q_cpp, q_py))
    assert err.max() < 0.05, err.max()   # float32 vs float64 over 1400 steps


def _sim_csv(tmp_path, with_mag):
    s = S.simulate(duration=14)
    key = "RightForeArm"
    cols = [s.gyr[key], s.acc[key]] + ([s.mag[key]] if with_mag else [])
    csv = tmp_path / "in.csv"
    np.savetxt(csv, np.hstack(cols), delimiter=",", fmt="%.9f")
    return s, key, csv


@pytest.mark.parametrize("with_mag", [False, True])
def test_vqf_parity_double(exe, tmp_path, with_mag):
    """Vendored C++ VQF (double) == the Python vqf package, sample for sample."""
    s, key, csv = _sim_csv(tmp_path, with_mag)
    args = [exe, "vqf", str(csv)] + (["mag"] if with_mag else [])
    q_cpp = np.loadtxt(subprocess.run(args, capture_output=True, text=True, check=True).stdout.splitlines(), delimiter=",")
    q_py = run_filter("vqf", s.gyr[key], s.acc[key], 0.01, mag=s.mag[key] if with_mag else None)
    assert np.degrees(Q.angle_between(q_cpp, q_py)).max() < 1e-3


@pytest.mark.parametrize("with_mag", [False, True])
def test_vqf_parity_single_precision(exe_float, tmp_path, with_mag):
    """The ESP32 float build stays within 0.1 deg of the double reference over 14 s."""
    s, key, csv = _sim_csv(tmp_path, with_mag)
    args = [exe_float, "vqf", str(csv)] + (["mag"] if with_mag else [])
    q_cpp = np.loadtxt(subprocess.run(args, capture_output=True, text=True, check=True).stdout.splitlines(), delimiter=",")
    q_py = run_filter("vqf", s.gyr[key], s.acc[key], 0.01, mag=s.mag[key] if with_mag else None)
    assert np.degrees(Q.angle_between(q_cpp, q_py)).max() < 0.1


def test_packet_bytes_decode_in_python(exe):
    lines = subprocess.run([exe, "packet"], capture_output=True, text=True, check=True).stdout.split()
    f = P.decode(bytes.fromhex(lines[0]))
    assert f.seq == 42 and f.t_us == 123456 and f.calibrate
    assert f.status == {0: P.STATUS_OK, 4: P.STATUS_SATURATED}
    assert np.allclose(f.quats[4], [0.5, -0.5, 0.5, -0.5], atol=1e-4)
    # byte-identical to the Python encoder
    ref = P.encode_quat(42, 123456, {0: [1, 0, 0, 0], 4: [0.5, -0.5, 0.5, -0.5]}, P.FLAG_CALIBRATE,
                        {4: P.STATUS_SATURATED})
    assert bytes.fromhex(lines[0]) == ref
    r = P.decode(bytes.fromhex(lines[1]))
    acc, gyr = r.raw[5]
    assert np.allclose(acc, [0.1, -9.81, 0.25], atol=1e-6) and np.allclose(gyr, [1.5, 0, -0.003], atol=1e-6)
    r9 = P.decode(bytes.fromhex(lines[2]))
    assert r9.type == P.TYPE_RAW9 and r9.flags == P.FLAG_MAG
    assert np.allclose(r9.mag[2], [0.2, -0.4, 0.1], atol=1e-6)
    ref9 = P.encode_raw9(44, 8, {2: ([0.1, -9.81, 0.25], [1.5, 0, -0.003], [0.2, -0.4, 0.1])}, P.FLAG_MAG)
    assert bytes.fromhex(lines[2]) == ref9


def test_firmware_main_compiles_against_arduino_stubs(tmp_path):
    stubs = os.path.join(ROOT, "firmware", "test", "host", "arduino_stubs")
    out = str(tmp_path / "fw_main")
    subprocess.run([CXX, "-std=c++17", "-Wall", "-Wextra", "-Werror", "-DVQF_SINGLE_PRECISION", f"-I{INC}",
                    f"-I{VQF_DIR}", f"-I{stubs}", os.path.join(stubs, "main_host.cpp"), "-o", out], check=True)
    r = subprocess.run([out], capture_output=True, text=True, timeout=30)
    assert r.returncode == 0 and "1000 loop iterations" in r.stdout
