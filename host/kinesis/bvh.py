"""BVH export so takes open in Blender, MotionBuilder, Unity, Cascadeur, etc.

All joints use a T-pose rest with axes aligned to the world, so the local rotation
of a joint is simply  q_local = q_wparent^-1 * q_wchild  (Kinesis segment rotations
are already "rotation since T-pose"). BVH is Y-up; Kinesis world is Z-up, so every
rotation is conjugated by the Z-up -> Y-up change of basis.
"""
from __future__ import annotations

import numpy as np

from . import quat as Q
from .skeleton import END_SITES, Node

# Z-up (x, y, z) -> Y-up (x, z, -y): rotation of -90 deg about X
_C = Q.from_axis_angle([1, 0, 0], -np.pi / 2)


def _to_yup_vec(v):
    x, y, z = v
    return (x, z, -y)


def _euler_zxy_deg(q: np.ndarray) -> np.ndarray:
    """Decompose into intrinsic Z, X, Y (BVH channel order 'Zrotation Xrotation Yrotation')."""
    R = Q.to_matrix(q)
    x = np.arcsin(np.clip(R[..., 2, 1], -1, 1))
    z = np.arctan2(-R[..., 0, 1], R[..., 1, 1])
    y = np.arctan2(-R[..., 2, 0], R[..., 2, 2])
    return np.degrees(np.stack([z, x, y], axis=-1))


def write_bvh(path: str, nodes: list[Node], seg: dict, dt: float, scale: float = 100.0) -> None:
    """seg: key -> (N, 4) segment orientations (q_wseg). Units: centimetres by default."""
    keys = [n.key for n in nodes]
    children = {k: [n.key for n in nodes if n.parent == k] for k in keys}
    root = next(n for n in nodes if n.parent is None or n.parent not in keys)
    by_key = {n.key: n for n in nodes}
    order: list[str] = []
    lines: list[str] = ["HIERARCHY"]

    def emit(key: str, depth: int):
        n = by_key[key]
        ind = "  " * depth
        off = _to_yup_vec(n.offset)
        head = "ROOT" if key == root.key else "JOINT"
        lines.append(f"{ind}{head} {key}")
        lines.append(f"{ind}{{")
        lines.append(f"{ind}  OFFSET {off[0]*scale:.4f} {off[1]*scale:.4f} {off[2]*scale:.4f}")
        if key == root.key:
            lines.append(f"{ind}  CHANNELS 6 Xposition Yposition Zposition Zrotation Xrotation Yrotation")
        else:
            lines.append(f"{ind}  CHANNELS 3 Zrotation Xrotation Yrotation")
        order.append(key)
        for c in children[key]:
            emit(c, depth + 1)
        if not children[key]:
            e = _to_yup_vec(END_SITES.get(key, (0.0, 0.0, 0.1)))
            lines.append(f"{ind}  End Site")
            lines.append(f"{ind}  {{")
            lines.append(f"{ind}    OFFSET {e[0]*scale:.4f} {e[1]*scale:.4f} {e[2]*scale:.4f}")
            lines.append(f"{ind}  }}")
        lines.append(f"{ind}}}")

    emit(root.key, 0)
    n_frames = len(next(iter(seg.values())))
    lines += ["MOTION", f"Frames: {n_frames}", f"Frame Time: {dt:.6f}"]

    local = {}
    for k in order:
        p = by_key[k].parent
        q = seg[k] if p is None or p not in seg else Q.mul(Q.conj(seg[p]), seg[k])
        local[k] = _euler_zxy_deg(Q.mul(Q.mul(_C, q), Q.conj(_C)))

    root_pos = np.asarray(_to_yup_vec(root.offset)) * scale
    for i in range(n_frames):
        row = [f"{v:.4f}" for v in root_pos]
        for k in order:
            row += [f"{v:.4f}" for v in local[k][i]]
        lines.append(" ".join(row))
    with open(path, "w", newline="\n") as fh:
        fh.write("\n".join(lines) + "\n")
