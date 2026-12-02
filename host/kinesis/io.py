"""Take files: one CSV row per frame, columns  time, <Node>_w, <Node>_x, <Node>_y, <Node>_z ..."""
from __future__ import annotations

import csv

import numpy as np


def write_take(path: str, t: np.ndarray, seg: dict) -> None:
    keys = list(seg)
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["time"] + [f"{k}_{c}" for k in keys for c in "wxyz"])
        for i in range(len(t)):
            w.writerow([f"{t[i]:.4f}"] + [f"{v:.6f}" for k in keys for v in seg[k][i]])


def read_take(path: str) -> tuple[np.ndarray, dict]:
    with open(path, newline="") as fh:
        rows = list(csv.reader(fh))
    head, data = rows[0], np.array(rows[1:], float)
    t = data[:, 0]
    seg = {}
    for j in range(1, len(head), 4):
        key = head[j].rsplit("_", 1)[0]
        seg[key] = data[:, j:j + 4]
    return t, seg


def read_legacy_multinode(path: str) -> tuple[np.ndarray, dict]:
    """matlab/Kinematic_Chain_Simulation.m output (Spine_W..., Arm_W...)."""
    with open(path, newline="") as fh:
        r = list(csv.DictReader(fh))
    t = np.array([float(x["Time"]) for x in r])
    seg = {
        "Chest": np.array([[float(x[f"Spine_{c}"]) for c in "WXYZ"] for x in r]),
        "LeftUpperArm": np.array([[float(x[f"Arm_{c}"]) for c in "WXYZ"] for x in r]),
    }
    return t, seg
