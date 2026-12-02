"""Kinesis command line.

    kinesis hub     [--source sim|take.csv|legacy.csv] [--mode quat|raw] [--loop]
    kinesis listen  [--record take.csv] [--bvh take.bvh] [--seconds N]
    kinesis sim     --take out.csv [--bvh out.bvh]
    kinesis bench   [--out docs/img]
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
from .fusion import Madgwick, initial_from_accel
from .skeleton import BY_ID, BY_KEY, LEGACY_KEYS, active_nodes


# ----------------------------------------------------------------------------- hub
def _sim_frames(mode: str, nodes: int, seed: int, duration: float):
    """Yield (t, packet bytes) exactly as the ESP32 firmware would send them."""
    from . import sim as S
    from .pipeline import estimate_gyro_bias

    s = S.simulate(duration=duration, node_count=nodes, seed=seed)
    filters, bias = {}, {}
    for n in s.nodes:
        bias[n.key] = estimate_gyro_bias(s.gyr[n.key], 1 / s.dt)   # firmware boot calibration
        filters[n.key] = Madgwick(beta=0.05, q=initial_from_accel(s.acc[n.key][0]))
    for i, t in enumerate(s.t):
        flags = P.FLAG_CALIBRATE if i == s.cal_index else 0
        if mode == "raw":
            raw = {n.id: (s.acc[n.key][i], s.gyr[n.key][i] - bias[n.key]) for n in s.nodes}
            yield t, P.encode_raw(i, int(t * 1e6), raw, flags)
        else:
            qs = {n.id: filters[n.key].update(s.gyr[n.key][i] - bias[n.key], s.acc[n.key][i], None, s.dt)
                  for n in s.nodes}
            yield t, P.encode_quat(i, int(t * 1e6), qs, flags)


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
        frames = (_sim_frames(a.mode, a.nodes, a.seed, a.duration) if a.source == "sim"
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

    def __init__(self, rate: float = 100.0):
        self.dt = 1.0 / rate
        self.filters: dict[int, Madgwick] = {}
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
            flt = self.filters.get(nid)
            if flt is None:
                flt = self.filters[nid] = Madgwick(beta=0.05, q=initial_from_accel(acc))
            out[nid] = flt.update(gyr, acc, None, self.dt)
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
            if solver.cal:
                times.append(f.t_us / 1e6 if f.t_us else time.perf_counter() - t_start)
                frames.append(seg)
            if n % 100 == 0:
                sys.stdout.write(f"\r  {n} packets, lost {lost}, nodes {len(seg)}   ")
                sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    print(f"\n  received {n} packets, lost {lost}")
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


def main(argv=None):
    p = argparse.ArgumentParser(prog="kinesis", description="Kinesis low-cost inertial motion capture")
    sub = p.add_subparsers(dest="cmd", required=True)

    h = sub.add_parser("hub", help="virtual ESP32: stream simulated or recorded data over UDP")
    h.add_argument("--source", default="sim", help="'sim', a take CSV, or matlab Multi_Node_Data.csv")
    h.add_argument("--mode", choices=["quat", "raw"], default="quat")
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

    a = p.parse_args(argv)
    a.fn(a)


if __name__ == "__main__":
    main()
