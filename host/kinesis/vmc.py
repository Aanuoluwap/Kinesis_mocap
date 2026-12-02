"""VMC protocol output (Virtual Motion Capture, OSC over UDP).

Lets Kinesis drive anything that speaks VMC: VSeeFace, VMC4UE/VMC4B receivers,
Unity (EVMC4U), Warudo and similar. Default receiver port 39539.

Messages per frame, in one OSC bundle:
    /VMC/Ext/OK   1                                   (model loaded / tracking ok)
    /VMC/Ext/T    <seconds>
    /VMC/Ext/Root/Pos "root" 0 0 0  qx qy qz qw
    /VMC/Ext/Bone/Pos "<Unity HumanBodyBones name>" px py pz  qx qy qz qw   (local)

Bone rotations are LOCAL, relative to the parent bone, for a VRM-normalized
humanoid (all bones identity in the T-pose, axes aligned with the world), which
is exactly what Kinesis's T-pose-relative segment rotations are. Positions are
sent as zero: VMC receivers keep their own skeleton's bone offsets.

Frames: Kinesis world is right-handed Z-up with the actor facing -Y; Unity is
left-handed Y-up, actor facing +Z. The change of basis M maps (x, y, z) ->
(-x, z, -y) (det M = -1, a reflection), so a rotation R becomes M R M^T and a
quaternion (w, x, y, z) becomes (w, x, -z, y).

OSC encoding is written out here (it is ~40 lines) to keep the project MIT:
the common Python VMC package is AGPL-3.0.
"""
from __future__ import annotations

import socket
import struct

import numpy as np

from . import quat as Q

# Kinesis segment -> (VRM/Unity bone it drives, Kinesis parent segment for the local rotation)
BONE_MAP = {
    "Hips": ("Hips", None),
    "Chest": ("Chest", "Hips"),
    "Head": ("Head", "Chest"),
    "LeftUpperArm": ("LeftUpperArm", "Chest"),
    "RightUpperArm": ("RightUpperArm", "Chest"),
    "LeftForeArm": ("LeftLowerArm", "LeftUpperArm"),
    "RightForeArm": ("RightLowerArm", "RightUpperArm"),
}
# bones between tracked ones: held at identity so they follow their parent
IDENTITY_BONES = ("Spine", "UpperChest", "Neck", "LeftShoulder", "RightShoulder")

M = np.array([[-1.0, 0, 0], [0, 0, 1.0], [0, -1.0, 0]])


def to_unity(q: np.ndarray) -> np.ndarray:
    """Kinesis (w, x, y, z) -> Unity rotation as (w, x, y, z)."""
    q = np.asarray(q, float)
    return np.stack([q[..., 0], q[..., 1], -q[..., 3], q[..., 2]], axis=-1)


def local_rotations(seg: dict) -> dict:
    """{Unity bone: local Unity quaternion (w,x,y,z)} from Kinesis segment rotations (T-pose relative)."""
    out = {b: Q.IDENTITY.copy() for b in IDENTITY_BONES}
    for key, q in seg.items():
        if key not in BONE_MAP:
            continue
        bone, parent = BONE_MAP[key]
        p = seg.get(parent) if parent else None
        local = q if p is None else Q.mul(Q.conj(p), q)
        out[bone] = Q.canonical(to_unity(local))
    return out


# --------------------------------------------------------------------------- OSC
def _pad(b: bytes) -> bytes:
    return b + b"\0" * (4 - len(b) % 4)


def _osc_string(s: str) -> bytes:
    return _pad(s.encode("utf-8"))


def osc_message(address: str, *args) -> bytes:
    tags, payload = ",", b""
    for a in args:
        if isinstance(a, str):
            tags += "s"
            payload += _osc_string(a)
        elif isinstance(a, (int, np.integer)) and not isinstance(a, bool):
            tags += "i"
            payload += struct.pack(">i", int(a))
        else:
            tags += "f"
            payload += struct.pack(">f", float(a))
    return _osc_string(address) + _osc_string(tags) + payload


def osc_bundle(messages: list[bytes]) -> bytes:
    out = _osc_string("#bundle") + struct.pack(">Q", 1)   # timetag 1 = "immediately"
    for m in messages:
        out += struct.pack(">i", len(m)) + m
    return out


def frame_bundle(seg: dict, t: float) -> bytes:
    msgs = [osc_message("/VMC/Ext/OK", 1), osc_message("/VMC/Ext/T", float(t)),
            osc_message("/VMC/Ext/Root/Pos", "root", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)]
    for bone, q in local_rotations(seg).items():
        w, x, y, z = q
        msgs.append(osc_message("/VMC/Ext/Bone/Pos", bone, 0.0, 0.0, 0.0, x, y, z, w))
    return osc_bundle(msgs)


class VMCSender:
    def __init__(self, host: str = "127.0.0.1", port: int = 39539):
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(self, seg: dict, t: float) -> None:
        self.sock.sendto(frame_bundle(seg, t), self.addr)

    def close(self):
        self.sock.close()


def parse_target(text: str) -> tuple[str, int]:
    host, _, port = text.rpartition(":")
    return (host or "127.0.0.1", int(port)) if port.isdigit() else (text, 39539)
