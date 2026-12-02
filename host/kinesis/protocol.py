"""Kinesis wire protocol v1 (UDP, little-endian). Spec: docs/protocol.md.

Header (16 bytes)
    uint16 magic      0x4B4E ('KN')
    uint8  version    1
    uint8  type       1 = QUAT, 2 = RAW, 3 = RAW9
    uint32 seq        packet counter
    uint32 t_us       device timestamp, microseconds (wraps)
    uint8  node_count
    uint8  flags      bit0 = CALIBRATE (button pressed / T-pose now)
                      bit1 = MAG (9-DoF data present / quats are magnetically referenced)
    uint16 reserved

QUAT record (10 bytes):  uint8 id, uint8 status, int16 w, x, y, z   (Q14: 1.0 == 16384)
RAW  record (26 bytes):  uint8 id, uint8 status, float32 ax, ay, az (m/s^2), gx, gy, gz (rad/s)
RAW9 record (38 bytes):  RAW + float32 mx, my, mz (magnetometer, device-calibrated if CALMAG set)

The C++ side lives in firmware/include/kinesis_protocol.h and must stay in sync.
The first prototype's JSON packets ({"Spine": [w,x,y,z], ...}) are still decoded.
"""
from __future__ import annotations

import json
import struct
from dataclasses import dataclass, field

import numpy as np

MAGIC = 0x4B4E
VERSION = 1
TYPE_QUAT = 1
TYPE_RAW = 2
TYPE_RAW9 = 3
FLAG_CALIBRATE = 0x01
FLAG_MAG = 0x02
Q14 = 16384.0

STATUS_OK = 0
STATUS_MISSING = 1     # sensor did not answer on the I2C mux
STATUS_SATURATED = 2   # accel/gyro clipped this sample

_HDR = struct.Struct("<HBBIIBBH")
_QREC = struct.Struct("<BBhhhh")
_RREC = struct.Struct("<BB6f")
_R9REC = struct.Struct("<BB9f")


@dataclass
class Frame:
    type: int
    seq: int = 0
    t_us: int = 0
    flags: int = 0
    quats: dict = field(default_factory=dict)    # id -> np.array(4)
    raw: dict = field(default_factory=dict)      # id -> (acc(3), gyr(3))
    mag: dict = field(default_factory=dict)      # id -> mag(3), RAW9 only
    status: dict = field(default_factory=dict)   # id -> status
    legacy_keys: dict | None = None              # key -> quat (JSON packets)

    @property
    def calibrate(self) -> bool:
        return bool(self.flags & FLAG_CALIBRATE)


def encode_quat(seq: int, t_us: int, quats: dict, flags: int = 0, status: dict | None = None) -> bytes:
    status = status or {}
    out = bytearray(_HDR.pack(MAGIC, VERSION, TYPE_QUAT, seq & 0xFFFFFFFF, t_us & 0xFFFFFFFF,
                              len(quats), flags, 0))
    for nid, q in quats.items():
        q = np.asarray(q, float)
        q = q / np.linalg.norm(q)
        if q[0] < 0:
            q = -q
        w, x, y, z = (int(round(np.clip(v, -1.0, 1.0) * Q14 * 0.99994)) for v in q)
        out += _QREC.pack(nid, status.get(nid, STATUS_OK), w, x, y, z)
    return bytes(out)


def encode_raw(seq: int, t_us: int, raw: dict, flags: int = 0, status: dict | None = None) -> bytes:
    status = status or {}
    out = bytearray(_HDR.pack(MAGIC, VERSION, TYPE_RAW, seq & 0xFFFFFFFF, t_us & 0xFFFFFFFF,
                              len(raw), flags, 0))
    for nid, (a, g) in raw.items():
        out += _RREC.pack(nid, status.get(nid, STATUS_OK), *map(float, a), *map(float, g))
    return bytes(out)


def encode_raw9(seq: int, t_us: int, raw: dict, flags: int = 0, status: dict | None = None) -> bytes:
    """raw: id -> (acc, gyr, mag)."""
    status = status or {}
    out = bytearray(_HDR.pack(MAGIC, VERSION, TYPE_RAW9, seq & 0xFFFFFFFF, t_us & 0xFFFFFFFF,
                              len(raw), flags, 0))
    for nid, (a, g, m) in raw.items():
        out += _R9REC.pack(nid, status.get(nid, STATUS_OK), *map(float, a), *map(float, g), *map(float, m))
    return bytes(out)


def decode(buf: bytes) -> Frame:
    if buf[:1] == b"{":
        data = json.loads(buf.decode("utf-8"))
        return Frame(type=TYPE_QUAT, legacy_keys={k: np.asarray(v, float) for k, v in data.items()})
    if len(buf) < _HDR.size:
        raise ValueError("packet too short")
    magic, ver, typ, seq, t_us, count, flags, _ = _HDR.unpack_from(buf, 0)
    if magic != MAGIC or ver != VERSION:
        raise ValueError(f"bad magic/version {magic:#x}/{ver}")
    f = Frame(type=typ, seq=seq, t_us=t_us, flags=flags)
    off = _HDR.size
    rec = {TYPE_QUAT: _QREC, TYPE_RAW: _RREC, TYPE_RAW9: _R9REC}.get(typ)
    if rec is None:
        raise ValueError(f"unknown packet type {typ}")
    if len(buf) < off + count * rec.size:
        raise ValueError("truncated packet")
    for _ in range(count):
        vals = rec.unpack_from(buf, off)
        off += rec.size
        nid, st = vals[0], vals[1]
        f.status[nid] = st
        if typ == TYPE_QUAT:
            q = np.array(vals[2:], float) / Q14
            f.quats[nid] = q / np.linalg.norm(q)
        else:
            f.raw[nid] = (np.array(vals[2:5]), np.array(vals[5:8]))
            if typ == TYPE_RAW9:
                f.mag[nid] = np.array(vals[8:11])
    return f
