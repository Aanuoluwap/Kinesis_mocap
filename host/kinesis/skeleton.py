"""Kinesis upper-body node map.

World frame: Z up, actor faces -Y (Blender front view), actor's left = +X.
Every segment frame is defined to coincide with the world frame while the actor
holds a T-pose, so a segment orientation q_wseg is simply "rotation since T-pose".

``mount`` is the *nominal* sensor-on-segment orientation q_seg<-sensor from the
strapping convention in docs/hardware.md. Calibration only needs it to be right
to within a few degrees of yaw; tilt errors are removed exactly.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from . import quat as Q

_YAW180 = Q.from_axis_angle([0, 0, 1], np.pi)


@dataclass(frozen=True)
class Node:
    id: int
    key: str            # protocol / JSON key
    bone: str           # Mixamo bone name
    parent: str | None  # parent node key (for BVH + hierarchy)
    offset: tuple       # BVH joint offset from parent, metres, world Z-up at T-pose
    mount: tuple        # nominal q_seg<-sensor (w, x, y, z)


NODES: list[Node] = [
    Node(0, "Hips", "mixamorig:Hips", None, (0.0, 0.0, 1.00), tuple(Q.IDENTITY)),
    Node(1, "Chest", "mixamorig:Spine2", "Hips", (0.0, 0.0, 0.32), tuple(Q.IDENTITY)),
    Node(2, "Head", "mixamorig:Head", "Chest", (0.0, 0.0, 0.25), tuple(Q.IDENTITY)),
    Node(3, "LeftUpperArm", "mixamorig:LeftArm", "Chest", (0.18, 0.0, 0.12), tuple(Q.IDENTITY)),
    Node(4, "RightUpperArm", "mixamorig:RightArm", "Chest", (-0.18, 0.0, 0.12), tuple(_YAW180)),
    Node(5, "RightForeArm", "mixamorig:RightForeArm", "RightUpperArm", (-0.28, 0.0, 0.0), tuple(_YAW180)),
    # Optional 7th node - firmware and bridge support it, default build is 6 nodes.
    Node(6, "LeftForeArm", "mixamorig:LeftForeArm", "LeftUpperArm", (0.28, 0.0, 0.0), tuple(Q.IDENTITY)),
]

DEFAULT_NODE_COUNT = 6
BY_ID = {n.id: n for n in NODES}
BY_KEY = {n.key: n for n in NODES}

# Legacy keys from the first prototype (virtual_hub.py v1)
LEGACY_KEYS = {"Spine": "Chest", "LeftArm": "LeftUpperArm"}

# Bone end-segment lengths for BVH "End Site" (child-less nodes)
END_SITES = {"Head": (0.0, 0.0, 0.18), "RightForeArm": (-0.25, 0.0, 0.0),
             "LeftForeArm": (0.25, 0.0, 0.0), "LeftUpperArm": (0.28, 0.0, 0.0)}


def active_nodes(count: int = DEFAULT_NODE_COUNT) -> list[Node]:
    return NODES[:count]
