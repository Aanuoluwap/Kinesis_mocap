import socket
import struct

import numpy as np

from kinesis import quat as Q
from kinesis import vmc

rng = np.random.default_rng(5)


def parse_osc(buf: bytes):
    """Minimal OSC decoder (strings, ints, floats, bundles) for the tests."""
    def string(b, i):
        j = b.index(b"\0", i)
        return b[i:j].decode(), (j + 4) & ~3

    if buf.startswith(b"#bundle\0"):
        i, out = 16, []
        while i < len(buf):
            (n,) = struct.unpack_from(">i", buf, i)
            out += parse_osc(buf[i + 4:i + 4 + n])
            i += 4 + n
        return out
    addr, i = string(buf, 0)
    tags, i = string(buf, i)
    args = []
    for t in tags[1:]:
        if t == "s":
            s, i = string(buf, i)
            args.append(s)
        elif t == "i":
            args.append(struct.unpack_from(">i", buf, i)[0]); i += 4
        elif t == "f":
            args.append(struct.unpack_from(">f", buf, i)[0]); i += 4
    return [(addr, args)]


def test_unity_conversion_matches_change_of_basis():
    q = Q.normalize(rng.normal(size=(20, 4)))
    lhs = Q.to_matrix(vmc.to_unity(q))
    rhs = vmc.M @ Q.to_matrix(q) @ vmc.M.T
    assert np.allclose(lhs, rhs, atol=1e-12)
    # a raise of the actor's left arm (Kinesis: about +Y by -90 deg maps +X to +Z, i.e. arm up)
    up = Q.from_axis_angle([0, 1, 0], -np.pi / 2)
    assert np.allclose(Q.rotate(up, [1, 0, 0]), [0, 0, 1], atol=1e-12)
    left_arm_unity = vmc.M @ np.array([1.0, 0, 0])           # actor's left in Unity = -X
    assert np.allclose(Q.to_matrix(vmc.to_unity(up)) @ left_arm_unity, [0, 1, 0], atol=1e-12)


def test_tpose_is_identity_and_locals_compose():
    seg = {k: Q.IDENTITY.copy() for k in vmc.BONE_MAP}
    for bone, q in vmc.local_rotations(seg).items():
        assert np.allclose(q, Q.IDENTITY)
    seg = {k: Q.normalize(rng.normal(size=4)) for k in vmc.BONE_MAP}
    loc = vmc.local_rotations(seg)
    world_rfa = Q.mul(Q.mul(loc["Hips"], loc["Chest"]), Q.mul(loc["RightUpperArm"], loc["RightLowerArm"]))
    assert np.degrees(Q.angle_between(world_rfa, vmc.to_unity(seg["RightForeArm"]))) < 1e-6


def test_bundle_round_trip_over_udp():
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    rx.settimeout(2)
    port = rx.getsockname()[1]
    tx = vmc.VMCSender("127.0.0.1", port)
    seg = {"Hips": Q.from_axis_angle([0, 0, 1], 0.3), "Chest": Q.from_axis_angle([1, 0, 0], 0.2)}
    tx.send(seg, 1.25)
    msgs = parse_osc(rx.recv(65536))
    tx.close(); rx.close()
    addrs = [m[0] for m in msgs]
    assert addrs[:3] == ["/VMC/Ext/OK", "/VMC/Ext/T", "/VMC/Ext/Root/Pos"]
    bones = {m[1][0]: m[1][1:] for m in msgs if m[0] == "/VMC/Ext/Bone/Pos"}
    assert {"Hips", "Chest", "Spine", "Neck"} <= set(bones)
    qx, qy, qz, qw = bones["Hips"][3:]
    assert np.allclose([qw, qx, qy, qz], Q.canonical(vmc.to_unity(seg["Hips"])), atol=1e-6)
    assert dict(msgs)["/VMC/Ext/T"] == [1.25]


def test_parse_target():
    assert vmc.parse_target("192.168.1.5:39540") == ("192.168.1.5", 39540)
    assert vmc.parse_target("localhost") == ("localhost", 39539)
