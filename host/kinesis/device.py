"""Talking to the suit: command link (UDP 5006), data capture (UDP 5005),
and FakeSuit, a software suit that behaves like the firmware.

FakeSuit lets every tool here (calibration, VMC, Blender) be tried and tested
with no hardware: it answers the same text commands as firmware/include/commands.h,
streams QUAT / RAW / RAW9 packets, and has deliberately miscalibrated sensors
(accelerometer bias + scale, a hard/soft-iron magnetometer rotated off the IMU
axes) so that `kinesis calibrate` has real work to do.
"""
from __future__ import annotations

import socket
import threading
import time
from dataclasses import dataclass, field

import numpy as np

from . import protocol as P
from . import quat as Q

DATA_PORT = 5005
CMD_PORT = 5006


class DeviceLink:
    def __init__(self, device: str | None = None, cmd_port: int = CMD_PORT, data_port: int = DATA_PORT,
                 bind: str = "0.0.0.0"):
        self.data = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.data.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.data.bind((bind, data_port))
        self.cmd = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.cmd.bind((bind, 0))
        self.cmd_port = cmd_port
        self.device = device or self.discover()

    def discover(self, timeout: float = 5.0) -> str:
        """The suit's IP = the sender of the first data packet."""
        self.data.settimeout(timeout)
        try:
            _, (ip, _) = self.data.recvfrom(2048)
        except socket.timeout as e:
            raise RuntimeError("no suit found: is it powered and on the same network?") from e
        return ip

    def command(self, text: str, timeout: float = 1.5) -> list[str]:
        self.cmd.sendto(text.encode() + b"\n", (self.device, self.cmd_port))
        self.cmd.settimeout(timeout)
        lines: list[str] = []
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                buf, _ = self.cmd.recvfrom(4096)
            except socket.timeout:
                break
            for ln in buf.decode(errors="replace").splitlines():
                if ln:
                    lines.append(ln)
            if lines and (lines[-1].startswith("OK") or lines[-1].startswith("ERR")):
                return lines
        raise TimeoutError(f"no reply to {text!r} from {self.device}:{self.cmd_port}")

    def collect(self, seconds: float, want_type: int | None = None) -> list[P.Frame]:
        self.data.settimeout(0.5)
        out, end = [], time.monotonic() + seconds
        while time.monotonic() < end:
            try:
                buf, _ = self.data.recvfrom(2048)
            except socket.timeout:
                continue
            try:
                f = P.decode(buf)
            except ValueError:
                continue
            if want_type is None or f.type == want_type:
                out.append(f)
        return out

    def flush(self, seconds: float = 0.3):
        self.collect(seconds)

    def close(self):
        self.data.close()
        self.cmd.close()


# ---------------------------------------------------------------------------- fake suit
@dataclass
class _NodeCal:
    acc_b: np.ndarray = field(default_factory=lambda: np.zeros(3))
    acc_s: np.ndarray = field(default_factory=lambda: np.ones(3))
    acc_valid: bool = False
    mag_b: np.ndarray = field(default_factory=lambda: np.zeros(3))
    mag_A: np.ndarray = field(default_factory=lambda: np.eye(3))
    mag_valid: bool = False


class FakeSuit:
    """Software stand-in for the ESP32. Motion: 'tpose' (simulated performance),
    'face' (static on one of six faces, for accel calibration), 'tumble'
    (random rotation in the hand, for magnetometer calibration)."""

    def __init__(self, data_port: int = DATA_PORT, cmd_port: int = CMD_PORT, target: str = "127.0.0.1",
                 nodes: int = 6, rate: float = 100.0, seed: int = 11):
        rng = np.random.default_rng(seed)
        self.nodes, self.rate, self.dt = nodes, rate, 1.0 / rate
        self.target = (target, data_port)
        self.mode = P.TYPE_QUAT
        self.motion = "tumble"
        self.face = 0
        self.cal = [_NodeCal() for _ in range(8)]
        # the hardware's (unknown to the host) errors
        self.acc_bias = rng.normal(0, 0.25, (nodes, 3))
        self.acc_scale = 1 + rng.normal(0, 0.02, (nodes, 3))
        self.mag_D = []
        for _ in range(nodes):
            R = Q.to_matrix(Q.from_euler_zyx(*rng.normal(0, np.radians(15), 3)))
            S = np.diag(rng.uniform(0.7, 1.3, 3)) + rng.normal(0, 0.03, (3, 3))
            self.mag_D.append(0.5 * (S + S.T) / 2 @ R)
        self.mag_b = rng.normal(0, 0.4, (nodes, 3))
        self.m_world = np.array([0.0, np.cos(np.radians(-10)), np.sin(np.radians(-10))])
        self.q = np.tile(Q.IDENTITY, (nodes, 1))
        self.t = 0.0
        self.seq = 0
        self.cal_flag = 0
        self.rng = rng
        self._stop = threading.Event()
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.rx.bind(("127.0.0.1", cmd_port))
        self.rx.settimeout(0.002)
        self._threads: list[threading.Thread] = []

    # --- commands (same grammar as firmware/include/commands.h) ---
    def handle(self, line: str) -> list[str]:
        p = line.strip().split()
        if not p:
            return []
        c, args = p[0].upper(), p[1:]
        try:
            if c == "INFO":
                out = [f"NODE {i} imu=SIM mag=SIM acccal={int(self.cal[i].acc_valid)} magcal={int(self.cal[i].mag_valid)}"
                       for i in range(self.nodes)]
                return out + [f"MODE {self.mode - 1} FILTER VQF", "OK INFO"]
            if c == "MODE":
                self.mode = {"QUAT": P.TYPE_QUAT, "RAW": P.TYPE_RAW, "RAW9": P.TYPE_RAW9}[args[0].upper()]
                return [f"OK MODE {self.mode - 1}"]
            if c == "CALIBRATE":
                self.cal_flag = 3
                return ["OK CALIBRATE"]
            if c == "SAVE":
                return ["OK SAVE"]
            i = int(args[0])
            if not 0 <= i < 8:
                return ["ERR bad id"]
            if c == "CALACC":
                v = np.array(args[1:7], float)
                self.cal[i].acc_b, self.cal[i].acc_s, self.cal[i].acc_valid = v[:3], v[3:], True
                return [f"OK CALACC {i}"]
            if c == "CALMAG":
                v = np.array(args[1:13], float)
                self.cal[i].mag_b, self.cal[i].mag_A, self.cal[i].mag_valid = v[:3], v[3:].reshape(3, 3), True
                return [f"OK CALMAG {i}"]
            if c in ("CLEARACC", "CLEARMAG", "RESETCAL"):
                d = _NodeCal()
                if c != "CLEARMAG":
                    self.cal[i].acc_b, self.cal[i].acc_s, self.cal[i].acc_valid = d.acc_b, d.acc_s, False
                if c != "CLEARACC":
                    self.cal[i].mag_b, self.cal[i].mag_A, self.cal[i].mag_valid = d.mag_b, d.mag_A, False
                return [f"OK {c} {i}"]
        except (IndexError, ValueError, KeyError):
            return ["ERR usage"]
        return ["ERR unknown command"]

    # --- physics ---
    _FACES = [(0, 0, 0), (np.pi, 0, 0), (0, -np.pi / 2, 0), (0, np.pi / 2, 0), (np.pi / 2, 0, 0), (-np.pi / 2, 0, 0)]

    def _step_motion(self):
        n = self.nodes
        if self.motion == "face":
            roll, pitch, _ = self._FACES[self.face]
            target = Q.from_euler_zyx(0.0, pitch, roll)
            w = np.zeros((n, 3))
            self.q = np.tile(target, (n, 1))
        elif self.motion == "tumble":
            t = self.t
            w = np.array([[2.0 * np.sin(0.7 * t + k + j) + 1.2 * np.sin(1.9 * t + 2 * (k + j))
                           for k in (0.0, 1.3, 2.6)] for j in range(n)])
            self.q = Q.normalize(Q.mul(self.q, Q.from_rotvec(w * self.dt)))
        else:  # still, T-pose
            w = np.zeros((n, 3))
        return w

    def _sensors(self, w):
        up = Q.rotate(Q.conj(self.q), np.broadcast_to([0, 0, 9.80665], (self.nodes, 3)))
        m_s = Q.rotate(Q.conj(self.q), np.broadcast_to(self.m_world, (self.nodes, 3)))
        acc = up / self.acc_scale + self.acc_bias + self.rng.normal(0, 0.03, up.shape)
        mag = np.array([self.mag_D[i] @ m_s[i] for i in range(self.nodes)]) + self.mag_b
        mag += self.rng.normal(0, 0.002, mag.shape)
        gyr = w + self.rng.normal(0, 0.005, w.shape)
        for i in range(self.nodes):   # the device applies its stored calibration
            c = self.cal[i]
            if c.acc_valid:
                acc[i] = c.acc_s * (acc[i] - c.acc_b)
            if c.mag_valid:
                mag[i] = c.mag_A @ (mag[i] - c.mag_b)
        return acc, gyr, mag

    def calibrated_mag_error_deg(self, node: int) -> float:
        """Ground truth check for tests: angle between device-calibrated mag and the true field."""
        m_s = Q.rotate(Q.conj(self.q[node]), self.m_world)
        c = self.cal[node]
        raw = self.mag_D[node] @ m_s + self.mag_b[node]
        m = c.mag_A @ (raw - c.mag_b) if c.mag_valid else raw
        return float(np.degrees(np.arccos(np.clip(m @ m_s / np.linalg.norm(m) / np.linalg.norm(m_s), -1, 1))))

    def _tick(self):
        w = self._step_motion()
        acc, gyr, mag = self._sensors(w)
        flags = 0
        if self.cal_flag:
            flags |= P.FLAG_CALIBRATE
            self.cal_flag -= 1
        ids = range(self.nodes)
        t_us = int(self.t * 1e6)
        if self.mode == P.TYPE_QUAT:
            pkt = P.encode_quat(self.seq, t_us, {i: self.q[i] for i in ids}, flags)
        elif self.mode == P.TYPE_RAW:
            pkt = P.encode_raw(self.seq, t_us, {i: (acc[i], gyr[i]) for i in ids}, flags)
        else:
            pkt = P.encode_raw9(self.seq, t_us, {i: (acc[i], gyr[i], mag[i]) for i in ids}, flags)
        self.tx.sendto(pkt, self.target)
        self.seq += 1
        self.t += self.dt

    def _run_data(self):
        nxt = time.perf_counter()
        while not self._stop.is_set():
            self._tick()
            nxt += self.dt
            d = nxt - time.perf_counter()
            if d > 0:
                time.sleep(d)

    def _run_cmd(self):
        while not self._stop.is_set():
            try:
                buf, addr = self.rx.recvfrom(4096)
            except (socket.timeout, OSError):
                continue
            reply = self.handle(buf.decode(errors="replace"))
            if reply:
                self.rx.sendto(("\n".join(reply) + "\n").encode(), addr)

    def start(self):
        for fn in (self._run_data, self._run_cmd):
            th = threading.Thread(target=fn, daemon=True)
            th.start()
            self._threads.append(th)
        return self

    def stop(self):
        self._stop.set()
        for th in self._threads:
            th.join(timeout=1)
        self.tx.close()
        self.rx.close()
