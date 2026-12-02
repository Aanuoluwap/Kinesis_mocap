"""Kinesis command line.

    kinesis hub     [--source sim|take.csv|legacy.csv] [--mode quat|raw] [--loop]
    kinesis listen  [--record take.csv] [--bvh take.bvh] [--seconds N]
    kinesis sim     --take out.csv [--bvh out.bvh]
    kinesis bench   [--out docs/img]
    kinesis calibrate setup|accel|mag [--device IP] [--with-accel | --skip-accel]
    kinesis cmd "MODE RAW9" [--device IP]
    kinesis fakesuit            software suit for trying everything without hardware
    kinesis validate --video clip.mp4 --take sensors.csv
"""
from __future__ import annotations

import argparse
import socket
import sys
import time

import numpy as np

from . import protocol as P
from . import quat as Q
from .calibration import calibrate_node
from .fusion import VQF, Madgwick, initial_from_accel
from .skeleton import BY_ID, BY_KEY, LEGACY_KEYS, active_nodes


# ----------------------------------------------------------------------------- hub
def _sim_frames(mode: str, nodes: int, seed: int, duration: float, use_mag: bool = False,
                filt: str = "vqf"):
    """Yield (t, packet bytes) exactly as the ESP32 firmware would send them."""
    from . import sim as S
    from .pipeline import estimate_gyro_bias

    s = S.simulate(duration=duration, node_count=nodes, seed=seed)
    filters, bias = {}, {}
    for n in s.nodes:
        bias[n.key] = estimate_gyro_bias(s.gyr[n.key], 1 / s.dt)   # firmware boot calibration
        filters[n.key] = (VQF(s.dt, use_mag=use_mag) if filt == "vqf"
                          else Madgwick(beta=0.05, q=initial_from_accel(s.acc[n.key][0])))
    for i, t in enumerate(s.t):
        flags = P.FLAG_CALIBRATE if i == s.cal_index else 0
        if mode == "raw":
            raw = {n.id: (s.acc[n.key][i], s.gyr[n.key][i] - bias[n.key]) for n in s.nodes}
            yield t, P.encode_raw(i, int(t * 1e6), raw, flags)
        elif mode == "raw9":
            raw = {n.id: (s.acc[n.key][i], s.gyr[n.key][i] - bias[n.key], s.mag[n.key][i]) for n in s.nodes}
            yield t, P.encode_raw9(i, int(t * 1e6), raw, flags)
        else:
            qs = {n.id: filters[n.key].update(s.gyr[n.key][i] - bias[n.key], s.acc[n.key][i],
                                              s.mag[n.key][i] if use_mag else None, s.dt)
                  for n in s.nodes}
            yield t, P.encode_quat(i, int(t * 1e6), qs, flags | (P.FLAG_MAG if use_mag else 0))


def _take_frames(path: str):
    """Replay an already-calibrated take (segments) - calibration flag on frame 0."""
    from .io import read_legacy_multinode, read_take

    with open(path) as fh:
        head = fh.readline()
    t, seg = read_legacy_multinode(path) if head.startswith("Time,Spine_W") else read_take(path)
    ids = {k: BY_KEY[k].id for k in seg if k in BY_KEY}
    for i in range(len(t)):
        qs = {ids[k]: Q.mul(seg[k][i], BY_KEY[k].mount) for k in ids}   # back to sensor frame
        yield t[i], P.encode_quat(i, int(t[i] * 1e6), qs, P.FLAG_CALIBRATE if i == 0 else 0)


def cmd_hub(a):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    if a.broadcast:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    print(f"Kinesis virtual hub -> {a.host}:{a.port}  source={a.source} mode={a.mode}")
    while True:
        frames = (_sim_frames(a.mode, a.nodes, a.seed, a.duration, a.mag, a.filter) if a.source == "sim"
                  else _take_frames(a.source))
        t0 = time.perf_counter()
        sent = 0
        for t, pkt in frames:
            due = t0 + t / a.speed
            delay = due - time.perf_counter()
            if delay > 0.003:            # Windows sleep() is ~15 ms granular:
                time.sleep(delay - 0.002)  # sleep most of the way, then spin
            while time.perf_counter() < due:
                pass
            sock.sendto(pkt, (a.host, a.port))
            sent += 1
        print(f"  sent {sent} packets ({len(pkt)} bytes each)")
        if not a.loop:
            break


# -------------------------------------------------------------------------- listen
class LiveSolver:
    """Turns packets into calibrated segment orientations (same maths as the Blender bridge)."""

    def __init__(self, rate: float = 100.0, filt: str = "vqf"):
        self.dt = 1.0 / rate
        self.filt = filt
        self.filters: dict[int, object] = {}
        self.cal: dict[int, object] = {}
        self.last_q: dict[int, np.ndarray] = {}

    def sensor_quats(self, f: P.Frame) -> dict[int, np.ndarray]:
        if f.legacy_keys is not None:
            return {BY_KEY[LEGACY_KEYS.get(k, k)].id: q for k, q in f.legacy_keys.items()
                    if LEGACY_KEYS.get(k, k) in BY_KEY}
        if f.type == P.TYPE_QUAT:
            return f.quats
        out = {}
        for nid, (acc, gyr) in f.raw.items():
            mag = f.mag.get(nid)
            flt = self.filters.get(nid)
            if flt is None:
                flt = self.filters[nid] = (VQF(self.dt, use_mag=mag is not None) if self.filt == "vqf"
                                           else Madgwick(beta=0.05, q=initial_from_accel(acc)))
            out[nid] = flt.update(gyr, acc, mag, self.dt)
        return out

    def step(self, f: P.Frame) -> dict[str, np.ndarray]:
        qs = self.sensor_quats(f)
        self.last_q.update(qs)
        if f.calibrate or (f.legacy_keys is not None and not self.cal):
            self.calibrate()
        return {BY_ID[i].key: (self.cal[i].apply(q) if i in self.cal else q) for i, q in qs.items()}

    def calibrate(self):
        self.cal = {i: calibrate_node(q, BY_ID[i].mount) for i, q in self.last_q.items()}
        print(f"  T-pose calibration captured for {len(self.cal)} nodes")


def cmd_listen(a):
    from .bvh import write_bvh
    from .io import write_take

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((a.bind, a.port))
    sock.settimeout(1.0)
    solver = LiveSolver()
    times, frames = [], []
    sensor_t, sensor_q = [], []
    vmc_tx = None
    if a.vmc:
        from .vmc import VMCSender, parse_target
        vmc_tx = VMCSender(*parse_target(a.vmc))
        print(f"  VMC -> {vmc_tx.addr[0]}:{vmc_tx.addr[1]}")
    print(f"Listening on {a.bind}:{a.port}  (Ctrl+C to stop)")
    t_start = time.perf_counter()
    last_seq, lost, n = None, 0, 0
    try:
        while a.seconds <= 0 or time.perf_counter() - t_start < a.seconds:
            try:
                buf, _ = sock.recvfrom(2048)
            except socket.timeout:
                if n:
                    break
                continue
            f = P.decode(buf)
            if last_seq is not None and f.seq > last_seq + 1:
                lost += f.seq - last_seq - 1
            last_seq = f.seq
            seg = solver.step(f)
            n += 1
            t_now = f.t_us / 1e6 if f.t_us else time.perf_counter() - t_start
            if a.record_sensors:
                sensor_t.append(t_now)
                sensor_q.append({BY_ID[i].key: q.copy() for i, q in solver.last_q.items()})
            if solver.cal:
                times.append(t_now)
                frames.append(seg)
                if vmc_tx:
                    vmc_tx.send(seg, t_now)
            if n % 100 == 0:
                sys.stdout.write(f"\r  {n} packets, lost {lost}, nodes {len(seg)}   ")
                sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    print(f"\n  received {n} packets, lost {lost}")
    if vmc_tx:
        vmc_tx.close()
    if a.record_sensors and sensor_q:
        keys = sorted(sensor_q[-1], key=lambda k: BY_KEY[k].id)
        rows = [(t, q) for t, q in zip(sensor_t, sensor_q) if all(k in q for k in keys)]
        write_take(a.record_sensors, np.array([r[0] for r in rows]) - rows[0][0],
                   {k: np.array([r[1][k] for r in rows]) for k in keys})
        print(f"  wrote {a.record_sensors} (raw sensor orientations, for `kinesis validate`)")
    if frames and (a.record or a.bvh):
        keys = [k for k in frames[0]]
        seg = {k: np.array([fr[k] for fr in frames]) for k in keys}
        t = np.array(times) - times[0]
        if a.record:
            write_take(a.record, t, seg)
            print(f"  wrote {a.record}")
        if a.bvh:
            nodes = [BY_KEY[k] for k in sorted(keys, key=lambda k: BY_KEY[k].id)]
            dt = float(np.median(np.diff(t))) if len(t) > 1 else 0.01
            write_bvh(a.bvh, nodes, seg, dt)
            print(f"  wrote {a.bvh}")


# ----------------------------------------------------------------------------- sim
def cmd_sim(a):
    from . import sim as S
    from .bvh import write_bvh
    from .io import write_take
    from .pipeline import fuse_all, segments_from_sensors

    s = S.simulate(duration=a.duration, node_count=a.nodes, seed=a.seed)
    seg = s.truth_seg if a.truth else segments_from_sensors(fuse_all(s, "madgwick", beta=0.05), s.cal_index, s.nodes)
    if a.take:
        write_take(a.take, s.t, seg)
        print(f"wrote {a.take}")
    if a.bvh:
        write_bvh(a.bvh, s.nodes, seg, s.dt)
        print(f"wrote {a.bvh}")


def cmd_bench(a):
    from .bench import run
    run(a.out, a.duration)


# ------------------------------------------------------------------------ device tools
def cmd_calibrate(a):
    import sys

    from .calibrate import ACCEL_TRADEOFF, calibrate_accel, calibrate_mag, choose_accel
    from .device import DeviceLink

    link = DeviceLink(a.device, cmd_port=a.cmd_port, data_port=a.port)
    print(f"Suit at {link.device}")
    nodes = None if a.nodes == "all" else [int(x) for x in a.nodes.split(",")]
    def run_accel():
        def prompt(k, text):
            input(f"  Pose {k + 1}/6: hold the sensor(s) {text}, still, then press Enter...")
        calibrate_accel(link, prompt, nodes, seconds=a.seconds or 2.0)

    def run_mag():
        def start():
            input("  Take the sensors away from metal and laptops. Press Enter, then slowly "
                  "turn them through every direction (figure-eights) until told to stop...")
        calibrate_mag(link, start, seconds=a.seconds or 40.0, nodes=nodes)
        print("  Stop. Saved.")

    try:
        if a.what == "accel":
            print(ACCEL_TRADEOFF)
            run_accel()
        elif a.what == "mag":
            run_mag()
        else:  # setup: magnetometer (needed for 9-DoF), then the optional accelerometer step
            print("Step 1/2: magnetometer (needed for 9-DoF heading).")
            run_mag()
            print("\nStep 2/2: accelerometer (optional).")
            ask = input if sys.stdin.isatty() else None
            if choose_accel(ask, assume=a.accel):
                run_accel()
            print("Calibration done.")
    finally:
        link.close()


def cmd_cmd(a):
    from .device import DeviceLink

    link = DeviceLink(a.device, cmd_port=a.cmd_port, data_port=a.port)
    try:
        for line in link.command(" ".join(a.text)):
            print(line)
    finally:
        link.close()


def cmd_fakesuit(a):
    from .device import FakeSuit

    suit = FakeSuit(data_port=a.port, cmd_port=a.cmd_port, target=a.host, nodes=a.nodes)
    suit.motion = a.motion
    suit.start()
    print(f"FakeSuit streaming to {a.host}:{a.port}, commands on 127.0.0.1:{a.cmd_port} "
          f"(motion={a.motion}). Ctrl+C to stop.")
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        suit.stop()


def cmd_marker(a):
    import cv2

    img = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 0, 800)
    img = cv2.copyMakeBorder(img, 100, 100, 100, 100, cv2.BORDER_CONSTANT, value=255)
    cv2.imwrite(a.out, img)
    print(f"wrote {a.out}: print it, then measure the BLACK square's side and pass it as --marker-size (m)")


def cmd_validate(a):
    from .validate import run_validation

    run_validation(a.video, a.take, a.node, a.marker_size, a.fov, a.out, a.calib)


def main(argv=None):
    p = argparse.ArgumentParser(prog="kinesis", description="Kinesis low-cost inertial motion capture")
    sub = p.add_subparsers(dest="cmd", required=True)

    h = sub.add_parser("hub", help="virtual ESP32: stream simulated or recorded data over UDP")
    h.add_argument("--source", default="sim", help="'sim', a take CSV, or matlab Multi_Node_Data.csv")
    h.add_argument("--mode", choices=["quat", "raw", "raw9"], default="quat")
    h.add_argument("--mag", action="store_true", help="9-DoF: fuse the simulated magnetometer")
    h.add_argument("--filter", choices=["vqf", "madgwick"], default="vqf")
    h.add_argument("--host", default="127.0.0.1")
    h.add_argument("--port", type=int, default=5005)
    h.add_argument("--nodes", type=int, default=6)
    h.add_argument("--seed", type=int, default=7)
    h.add_argument("--duration", type=float, default=14.0)
    h.add_argument("--speed", type=float, default=1.0)
    h.add_argument("--loop", action="store_true")
    h.add_argument("--broadcast", action="store_true")
    h.set_defaults(fn=cmd_hub)

    l = sub.add_parser("listen", help="receive packets (hardware or hub), calibrate, record")
    l.add_argument("--bind", default="0.0.0.0")
    l.add_argument("--port", type=int, default=5005)
    l.add_argument("--record", help="write calibrated take CSV")
    l.add_argument("--bvh", help="write BVH")
    l.add_argument("--record-sensors", help="write raw sensor orientations (before calibration) CSV")
    l.add_argument("--vmc", help="also stream VMC protocol to HOST[:PORT] (default port 39539)")
    l.add_argument("--seconds", type=float, default=0)
    l.set_defaults(fn=cmd_listen)

    s = sub.add_parser("sim", help="generate a take offline")
    s.add_argument("--take")
    s.add_argument("--bvh")
    s.add_argument("--nodes", type=int, default=6)
    s.add_argument("--seed", type=int, default=7)
    s.add_argument("--duration", type=float, default=14.0)
    s.add_argument("--truth", action="store_true", help="export ground truth instead of fused estimate")
    s.set_defaults(fn=cmd_sim)

    b = sub.add_parser("bench", help="fusion benchmark + plots")
    b.add_argument("--out", default="docs/img")
    b.add_argument("--duration", type=float, default=120.0)
    b.set_defaults(fn=cmd_bench)

    def device_args(x):
        x.add_argument("--device", help="suit IP (default: auto-detect from its data packets)")
        x.add_argument("--port", type=int, default=5005)
        x.add_argument("--cmd-port", type=int, default=5006)

    c = sub.add_parser("calibrate", help="guided calibration: setup (mag, then optional accel), accel or mag")
    c.add_argument("what", choices=["setup", "accel", "mag"])
    ca = c.add_mutually_exclusive_group()
    ca.add_argument("--with-accel", dest="accel", action="store_const", const=True, default=None,
                    help="setup: run the accelerometer step without asking")
    ca.add_argument("--skip-accel", dest="accel", action="store_const", const=False,
                    help="setup: skip the accelerometer step without asking")
    c.add_argument("--nodes", default="all", help="'all' or e.g. 0,3,4")
    c.add_argument("--seconds", type=float, default=0)
    device_args(c)
    c.set_defaults(fn=cmd_calibrate)

    k = sub.add_parser("cmd", help="send a text command to the suit (INFO, MODE RAW9, ...)")
    k.add_argument("text", nargs="+")
    device_args(k)
    k.set_defaults(fn=cmd_cmd)

    f = sub.add_parser("fakesuit", help="software suit: same packets and commands as the firmware")
    f.add_argument("--host", default="127.0.0.1")
    f.add_argument("--port", type=int, default=5005)
    f.add_argument("--cmd-port", type=int, default=5006)
    f.add_argument("--nodes", type=int, default=6)
    f.add_argument("--motion", choices=["tumble", "face", "still"], default="tumble")
    f.set_defaults(fn=cmd_fakesuit)

    mk = sub.add_parser("marker", help="[experimental] write a printable ArUco marker (DICT_4X4_50, id 0) for validation")
    mk.add_argument("--out", default="kinesis_marker.png")
    mk.set_defaults(fn=cmd_marker)

    v = sub.add_parser("validate", help="[experimental] compare a recorded IMU take against ArUco marker video")
    v.add_argument("--video", required=True)
    v.add_argument("--take", required=True, help="raw sensor take from `kinesis listen --record-sensors`")
    v.add_argument("--node", default="0", help="node id or name in the take")
    v.add_argument("--marker-size", type=float, default=0.05, help="printed marker side, metres")
    v.add_argument("--fov", type=float, default=70.0, help="camera horizontal FOV, degrees (if no --calib)")
    v.add_argument("--calib", help="camera intrinsics .npz (K, dist) from OpenCV calibration")
    v.add_argument("--out", default="validation")
    v.set_defaults(fn=cmd_validate)

    a = p.parse_args(argv)
    a.fn(a)


if __name__ == "__main__":
    main()
