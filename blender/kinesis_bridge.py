bl_info = {
    "name": "Kinesis Live Bridge",
    "author": "Aanuoluwapo Oniyide",
    "version": (3, 1, 0),
    "blender": (3, 6, 0),
    "location": "View3D > Sidebar (N) > Kinesis",
    "description": "Drive a Mixamo rig live from Kinesis IMU mocap over UDP; calibrate, record, import takes",
    "category": "Animation",
}

"""
Kinesis Live Bridge v3
======================

Install: Edit > Preferences > Add-ons > Install... > kinesis_bridge.py
   (or open it in the Text Editor and press Run Script - re-running is safe).
Use:     3D View sidebar (N) > Kinesis > Start.  Stand in a T-pose and press
         Calibrate (or press the button on the suit / the virtual hub does it at 1 s).

What changed from v2
--------------------
* Correct bone maths. Sensors give *world* orientations; Blender pose channels are
  *local* (relative to the parent's posed frame and the bone's rest roll). v2 copied
  world quaternions into local channels, which only looks right when every parent is
  at rest. v3 solves the chain parent -> child:
      R_arm(b)  = R_obj^-1 * q_seg * R_obj * Rest_arm(b)
      basis(b)  = (Rest_parent^-1 Rest_b)^-1 * R_arm(parent)^-1 * R_arm(b)
* T-pose calibration (per-sensor heading + strap alignment), see docs/calibration.md.
* Binary Kinesis protocol v1 (and the old JSON packets).
* Spine/neck distribution: the hips->chest rotation is shared over Spine/Spine1/Spine2.
* Record to an Action (buffered, written with foreach_set - no frame drops) and
  Import Take CSV (from `kinesis listen --record`).
"""

import csv
import json
import math
import socket
import struct
import time

import bpy
from bpy.props import BoolProperty, FloatProperty, IntProperty, PointerProperty, StringProperty
from mathutils import Quaternion

# ----------------------------------------------------------------------------- nodes
YAW180 = Quaternion((0.0, 0.0, 0.0, 1.0))
NODES = [  # id, key, default bone, nominal strap mount (seg <- sensor)
    (0, "Hips", "mixamorig:Hips", Quaternion()),
    (1, "Chest", "mixamorig:Spine2", Quaternion()),
    (2, "Head", "mixamorig:Head", Quaternion()),
    (3, "LeftUpperArm", "mixamorig:LeftArm", Quaternion()),
    (4, "RightUpperArm", "mixamorig:RightArm", YAW180),
    (5, "RightForeArm", "mixamorig:RightForeArm", YAW180),
    (6, "LeftForeArm", "mixamorig:LeftForeArm", Quaternion()),
]
BY_ID = {n[0]: n for n in NODES}
BY_KEY = {n[1]: n for n in NODES}
LEGACY = {"Spine": "Chest", "LeftArm": "LeftUpperArm"}
# rotation from tracked parent node -> tracked child node shared by in-between bones
DISTRIBUTE = {
    "Chest": ["mixamorig:Spine", "mixamorig:Spine1", "mixamorig:Spine2"],
    "Head": ["mixamorig:Neck", "mixamorig:Head"],
}

# --------------------------------------------------------------------------- protocol
MAGIC, VERSION, T_QUAT, T_RAW, T_RAW9 = 0x4B4E, 1, 1, 2, 3
F_CAL = 0x01
HDR = struct.Struct("<HBBIIBBH")
QREC = struct.Struct("<BBhhhh")
RREC = struct.Struct("<BB6f")
R9REC = struct.Struct("<BB9f")


def decode(buf):
    """-> (flags, {node_key: Quaternion}, t_us).  RAW packets are fused with Madgwick."""
    if buf[:1] == b"{":
        d = json.loads(buf.decode("utf-8"))
        return 0, {LEGACY.get(k, k): Quaternion(v) for k, v in d.items() if LEGACY.get(k, k) in BY_KEY}, 0
    magic, ver, typ, seq, t_us, count, flags, _ = HDR.unpack_from(buf, 0)
    if magic != MAGIC or ver != VERSION:
        raise ValueError("not a Kinesis packet")
    out, off = {}, HDR.size
    for _ in range(count):
        if typ == T_QUAT:
            nid, st, w, x, y, z = QREC.unpack_from(buf, off)
            off += QREC.size
            q = Quaternion((w, x, y, z))
        elif typ == T_RAW:
            nid, st, ax, ay, az, gx, gy, gz = RREC.unpack_from(buf, off)
            off += RREC.size
            q = _madgwick(nid, (gx, gy, gz), (ax, ay, az))
        else:  # RAW9: the bridge fuses 6-DoF only; use QUAT mode (VQF on the suit) for 9-DoF
            nid, st, ax, ay, az, gx, gy, gz, _mx, _my, _mz = R9REC.unpack_from(buf, off)
            off += R9REC.size
            q = _madgwick(nid, (gx, gy, gz), (ax, ay, az))
        if nid in BY_ID and st == 0:
            q.normalize()
            out[BY_ID[nid][1]] = q
    return flags, out, t_us


_FILTERS = {}


def _madgwick(nid, g, a, dt=0.01, beta=0.05):
    """Same filter as host/kinesis/fusion.py (6-DoF), for RAW-mode packets."""
    q = _FILTERS.get(nid)
    ax, ay, az = a
    n = math.sqrt(ax * ax + ay * ay + az * az) or 1.0
    ax, ay, az = ax / n, ay / n, az / n
    if q is None:  # initialise tilt from gravity
        up = (ax, ay, az)
        axis = (up[1], -up[0], 0.0)
        s = math.hypot(axis[0], axis[1])
        q = Quaternion((1, 0, 0, 0)) if s < 1e-9 else Quaternion((axis[0] / s, axis[1] / s, 0), math.atan2(s, up[2]))
    q0, q1, q2, q3 = q
    gx, gy, gz = g
    qd = [0.5 * (-q1 * gx - q2 * gy - q3 * gz), 0.5 * (q0 * gx + q2 * gz - q3 * gy),
          0.5 * (q0 * gy - q1 * gz + q3 * gx), 0.5 * (q0 * gz + q1 * gy - q2 * gx)]
    f = (2 * (q1 * q3 - q0 * q2) - ax, 2 * (q0 * q1 + q2 * q3) - ay, 2 * (0.5 - q1 * q1 - q2 * q2) - az)
    s = (-2 * q2 * f[0] + 2 * q1 * f[1], 2 * q3 * f[0] + 2 * q0 * f[1] - 4 * q1 * f[2],
         -2 * q0 * f[0] + 2 * q3 * f[1] - 4 * q2 * f[2], 2 * q1 * f[0] + 2 * q2 * f[1])
    sn = math.sqrt(sum(v * v for v in s))
    if sn > 1e-12:
        qd = [qd[i] - beta * s[i] / sn for i in range(4)]
    q = Quaternion((q0 + qd[0] * dt, q1 + qd[1] * dt, q2 + qd[2] * dt, q3 + qd[3] * dt))
    q.normalize()
    _FILTERS[nid] = q
    return q.copy()


# ------------------------------------------------------------------------ calibration
def yaw_part(q):
    t = Quaternion((q.w, 0.0, 0.0, q.z))
    if t.magnitude < 1e-9:
        return Quaternion()
    t.normalize()
    return t


def make_calibration(q_cal, mount):
    W = yaw_part(q_cal @ mount.conjugated())
    M = W.conjugated() @ q_cal
    M.normalize()
    return W, M


# ----------------------------------------------------------------------------- state
def S():
    ns = bpy.app.driver_namespace
    if "kinesis_state" not in ns:
        ns["kinesis_state"] = {
            "sock": None, "timer": None, "latest": {}, "cal": {}, "seg": {},
            "packets": 0, "rate": 0.0, "t_rate": time.time(), "n_rate": 0,
            "rec": None, "rec_t0": None, "smooth": {},
        }
    return ns["kinesis_state"]


def segments(state, raw):
    """sensor quats -> calibrated segment rotations (rotation since T-pose, world)."""
    out = {}
    for key, q in raw.items():
        cal = state["cal"].get(key)
        if cal is None:
            continue
        W, M = cal
        out[key] = W.conjugated() @ q @ M.conjugated()
    return out


def calibrate_now(state):
    state["cal"] = {k: make_calibration(q, BY_KEY[k][3]) for k, q in state["latest"].items()}
    state["smooth"].clear()
    return len(state["cal"])


# ---------------------------------------------------------------------------- solver
def bone_map(props):
    return {key: getattr(props, f"bone_{key}") for _, key, _, _ in NODES}


def solve_pose(obj, seg, props):
    """Write pose-bone rotations so each tracked bone's world orientation is
    q_seg(world) * rest(world). Returns {bone_name: basis Quaternion} for the bones set."""
    R_obj = obj.matrix_world.to_quaternion()
    R_inv = R_obj.conjugated()
    bmap = bone_map(props)
    pose = obj.pose.bones
    target = {}  # bone name -> desired armature-space rotation

    for key, q in seg.items():
        bname = bmap.get(key)
        if bname and bname in pose:
            target[bname] = (R_inv @ q @ R_obj) @ pose[bname].bone.matrix_local.to_quaternion()

    # spread hips->chest and chest->head over the bones in between
    if props.distribute:
        for child, chain in DISTRIBUTE.items():
            cb = bmap.get(child)
            if cb not in target or not all(b in pose for b in chain):
                continue
            parent_bone = pose[chain[0]].parent
            parent_rot = _arm_rot(parent_bone, target, {}) if parent_bone else Quaternion()
            rest_parent = parent_bone.bone.matrix_local.to_quaternion() if parent_bone else Quaternion()
            # whole-chain rotation, relative to its rest, in armature space
            total = target[cb] @ pose[cb].bone.matrix_local.to_quaternion().conjugated() @ \
                (parent_rot @ rest_parent.conjugated()).conjugated()
            for i, b in enumerate(chain[:-1]):
                frac = Quaternion().slerp(total, (i + 1) / len(chain))
                target[b] = frac @ (parent_rot @ rest_parent.conjugated()) @ pose[b].bone.matrix_local.to_quaternion()

    cache, written = {}, {}
    for pb in _hierarchy_order(obj):
        if pb.name not in target:
            continue
        arm = target[pb.name]
        if pb.parent:
            rest_rel = pb.parent.bone.matrix_local.to_quaternion().conjugated() @ pb.bone.matrix_local.to_quaternion()
            basis = rest_rel.conjugated() @ _arm_rot(pb.parent, target, cache).conjugated() @ arm
        else:
            basis = pb.bone.matrix_local.to_quaternion().conjugated() @ arm
        basis.normalize()
        if props.smoothing > 0:
            prev = S()["smooth"].get(pb.name)
            if prev is not None:
                basis = prev.slerp(basis, 1.0 - props.smoothing)
            S()["smooth"][pb.name] = basis.copy()
        if pb.rotation_mode != "QUATERNION":
            pb.rotation_mode = "QUATERNION"
        basis.make_compatible(pb.rotation_quaternion)
        pb.rotation_quaternion = basis
        written[pb.name] = basis
    return written


def _arm_rot(pb, target, cache):
    """Armature-space rotation of pose bone pb given the targets being applied now."""
    if pb is None:
        return Quaternion()
    if pb.name in target:
        return target[pb.name]
    if pb.name in cache:
        return cache[pb.name]
    rest = pb.bone.matrix_local.to_quaternion()
    if pb.parent:
        rest_rel = pb.parent.bone.matrix_local.to_quaternion().conjugated() @ rest
        r = _arm_rot(pb.parent, target, cache) @ rest_rel @ pb.rotation_quaternion
    else:
        r = rest @ pb.rotation_quaternion
    cache[pb.name] = r
    return r


def _hierarchy_order(obj):
    out = []

    def walk(pb):
        out.append(pb)
        for c in pb.children:
            walk(c)

    for pb in obj.pose.bones:
        if pb.parent is None:
            walk(pb)
    return out


# --------------------------------------------------------------------------- recording
def rec_start(state):
    state["rec"] = {}
    state["rec_t0"] = None


def rec_push(state, t, written):
    if state["rec"] is None:
        return
    if state["rec_t0"] is None:
        state["rec_t0"] = t
    for b, q in written.items():
        state["rec"].setdefault(b, []).append((t - state["rec_t0"], tuple(q)))


def write_action(obj, samples, name, fps, start_frame=1):
    """samples: bone -> [(t_seconds, (w,x,y,z)), ...]  -> new Action on obj."""
    if obj.animation_data is None:
        obj.animation_data_create()
    act = bpy.data.actions.new(name)
    obj.animation_data.action = act
    for bone, seq in samples.items():
        if not seq:
            continue
        frames = [start_frame + t * fps for t, _ in seq]
        path = f'pose.bones["{bone}"].rotation_quaternion'
        for i in range(4):
            fc = _new_fcurve(obj, act, path, i, bone)
            fc.keyframe_points.add(len(seq))
            co = []
            for f, (_, q) in zip(frames, seq):
                co += [f, q[i]]
            fc.keyframe_points.foreach_set("co", co)
            fc.keyframe_points.foreach_set("interpolation", [1] * len(seq))  # LINEAR
            fc.update()
    return act


def _new_fcurve(obj, act, path, index, group):
    """Blender 4.4+ (layered actions) vs. older versions."""
    if hasattr(act, "fcurve_ensure_for_datablock"):
        return act.fcurve_ensure_for_datablock(obj, path, index=index, group_name=group)
    return act.fcurves.new(path, index=index, action_group=group)


def import_take(obj, path, props, fps):
    """Bake a take CSV (time, <Node>_w,x,y,z ...) - already calibrated segment rotations."""
    with open(path, newline="") as fh:
        rows = list(csv.reader(fh))
    head = rows[0]
    keys = [head[j].rsplit("_", 1)[0] for j in range(1, len(head), 4)]
    legacy = head[1].startswith("Spine_")
    if legacy:  # matlab Multi_Node_Data.csv
        keys = ["Chest", "LeftUpperArm"]
    samples = {}
    for r in rows[1:]:
        t = float(r[0])
        seg = {k: Quaternion([float(v) for v in r[1 + 4 * i: 5 + 4 * i]]) for i, k in enumerate(keys)}
        written = solve_pose(obj, seg, props)
        for b, q in written.items():
            samples.setdefault(b, []).append((t, tuple(q)))
    for pb in obj.pose.bones:  # leave the rig at rest; the action drives it now
        pb.rotation_quaternion = Quaternion()
    act = write_action(obj, samples, f"Kinesis_{bpy.path.display_name_from_filepath(path)}", fps)
    n = len(rows) - 1
    bpy.context.scene.frame_end = max(bpy.context.scene.frame_end, int(1 + float(rows[-1][0]) * fps))
    return act, n


# ------------------------------------------------------------------------------- live
def _tick():
    st = S()
    props = bpy.context.scene.kinesis
    sock = st["sock"]
    if sock is None:
        return None
    obj = props.armature
    got = False
    try:
        while True:
            buf, _ = sock.recvfrom(2048)
            try:
                flags, raw, t_us = decode(buf)
            except Exception:
                continue
            st["latest"].update(raw)
            st["packets"] += 1
            st["n_rate"] += 1
            if flags & F_CAL or (props.auto_calibrate and not st["cal"] and len(st["latest"]) > 0):
                calibrate_now(st)
            st["last_t"] = t_us / 1e6 if t_us else time.time()
            got = True
    except BlockingIOError:
        pass
    except OSError:
        return 0.1
    now = time.time()
    if now - st["t_rate"] > 1.0:
        st["rate"] = st["n_rate"] / (now - st["t_rate"])
        st["n_rate"], st["t_rate"] = 0, now
    if got and obj is not None and st["cal"]:
        written = solve_pose(obj, segments(st, st["latest"]), props)
        rec_push(st, st.get("last_t", now), written)
    return 1.0 / 120.0


def start_listening(port):
    st = S()
    stop_listening()
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("0.0.0.0", port))
    s.setblocking(False)
    st["sock"] = s
    _FILTERS.clear()
    st["timer"] = _tick
    bpy.app.timers.register(_tick, persistent=True)


def stop_listening():
    st = S()
    if st.get("timer") and bpy.app.timers.is_registered(st["timer"]):
        bpy.app.timers.unregister(st["timer"])
    st["timer"] = None
    if st.get("sock"):
        try:
            st["sock"].close()
        except Exception:
            pass
    st["sock"] = None


# -------------------------------------------------------------------------------- UI
def _armature_poll(self, obj):
    return obj.type == "ARMATURE"


class KinesisProps(bpy.types.PropertyGroup):
    port: IntProperty(name="Port", default=5005, min=1, max=65535)
    armature: PointerProperty(name="Rig", type=bpy.types.Object, poll=_armature_poll)
    distribute: BoolProperty(name="Spread spine/neck", default=True,
                             description="Share hips->chest and chest->head rotation across in-between bones")
    auto_calibrate: BoolProperty(name="Auto-calibrate on first packet", default=False)
    smoothing: FloatProperty(name="Smoothing", default=0.0, min=0.0, max=0.95,
                             description="Low-pass on bone rotations (0 = off)")
    take_path: StringProperty(name="Take CSV", subtype="FILE_PATH")


for _id, _key, _bone, _ in NODES:
    KinesisProps.__annotations__[f"bone_{_key}"] = StringProperty(name=_key, default=_bone)


class KINESIS_OT_start(bpy.types.Operator):
    bl_idname = "kinesis.start"
    bl_label = "Start"
    bl_description = "Listen for Kinesis packets on the UDP port"

    def execute(self, ctx):
        p = ctx.scene.kinesis
        if p.armature is None:
            arms = [o for o in ctx.scene.objects if o.type == "ARMATURE"]
            if arms:
                p.armature = arms[0]
        try:
            start_listening(p.port)
        except OSError as e:
            self.report({"ERROR"}, f"Port {p.port}: {e}")
            return {"CANCELLED"}
        if p.armature and p.armature.animation_data:
            S()["saved_action"] = p.armature.animation_data.action
            p.armature.animation_data.action = None  # an active action would overwrite live poses
        self.report({"INFO"}, f"Kinesis listening on UDP {p.port}")
        return {"FINISHED"}


class KINESIS_OT_stop(bpy.types.Operator):
    bl_idname = "kinesis.stop"
    bl_label = "Stop"

    def execute(self, ctx):
        stop_listening()
        return {"FINISHED"}


class KINESIS_OT_calibrate(bpy.types.Operator):
    bl_idname = "kinesis.calibrate"
    bl_label = "Calibrate (T-pose)"
    bl_description = "Stand in a T-pose facing forward, then press"

    def execute(self, ctx):
        n = calibrate_now(S())
        self.report({"INFO"} if n else {"WARNING"}, f"Calibrated {n} nodes" if n else "No data yet")
        return {"FINISHED"}


class KINESIS_OT_record(bpy.types.Operator):
    bl_idname = "kinesis.record"
    bl_label = "Record"
    bl_description = "Start/stop recording the live performance into a new Action"

    def execute(self, ctx):
        st, p = S(), ctx.scene.kinesis
        if st["rec"] is None:
            rec_start(st)
            self.report({"INFO"}, "Recording...")
        else:
            samples, st["rec"] = st["rec"], None
            if p.armature and samples:
                fps = ctx.scene.render.fps / ctx.scene.render.fps_base
                act = write_action(p.armature, samples, "Kinesis_Take", fps, ctx.scene.frame_current)
                stop_listening()
                n = max(len(v) for v in samples.values())
                self.report({"INFO"}, f"Saved {act.name}: {n} samples (listener stopped so you can play it back)")
        return {"FINISHED"}


class KINESIS_OT_import(bpy.types.Operator):
    bl_idname = "kinesis.import_take"
    bl_label = "Import Take CSV"

    def execute(self, ctx):
        p = ctx.scene.kinesis
        if not p.armature or not p.take_path:
            self.report({"ERROR"}, "Pick a rig and a take CSV")
            return {"CANCELLED"}
        fps = ctx.scene.render.fps / ctx.scene.render.fps_base
        act, n = import_take(p.armature, bpy.path.abspath(p.take_path), p, fps)
        self.report({"INFO"}, f"{act.name}: {n} frames")
        return {"FINISHED"}


class KINESIS_PT_panel(bpy.types.Panel):
    bl_label = "Kinesis Mocap"
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "Kinesis"

    def draw(self, ctx):
        p, st, L = ctx.scene.kinesis, S(), self.layout
        L.prop(p, "armature")
        row = L.row(align=True)
        row.prop(p, "port")
        live = st.get("sock") is not None
        row.operator("kinesis.stop" if live else "kinesis.start", icon="PAUSE" if live else "PLAY")
        box = L.box()
        box.label(text=f"{'LIVE' if live else 'idle'}  {st['rate']:.0f} pkt/s  nodes {len(st['latest'])}", icon="RADIOBUT_ON" if live else "RADIOBUT_OFF")
        box.label(text=f"Calibrated: {len(st['cal'])} nodes" if st["cal"] else "Not calibrated - stand in T-pose")
        L.operator("kinesis.calibrate", icon="ARMATURE_DATA")
        recording = st.get("rec") is not None
        L.operator("kinesis.record", text="Stop & Save" if recording else "Record", icon="REC" if not recording else "SNAP_FACE")
        L.prop(p, "distribute")
        L.prop(p, "smoothing", slider=True)
        L.prop(p, "auto_calibrate")
        col = L.column(align=True)
        col.prop(p, "take_path")
        col.operator("kinesis.import_take", icon="IMPORT")
        sub = L.box()
        sub.label(text="Bone mapping")
        for _, key, _, _ in NODES:
            sub.prop(p, f"bone_{key}")


CLASSES = (KinesisProps, KINESIS_OT_start, KINESIS_OT_stop, KINESIS_OT_calibrate,
           KINESIS_OT_record, KINESIS_OT_import, KINESIS_PT_panel)


def register():
    for c in CLASSES:
        try:
            bpy.utils.register_class(c)
        except ValueError:  # re-run from the Text Editor
            bpy.utils.unregister_class(c)
            bpy.utils.register_class(c)
    bpy.types.Scene.kinesis = PointerProperty(type=KinesisProps)


def unregister():
    stop_listening()
    for c in reversed(CLASSES):
        try:
            bpy.utils.unregister_class(c)
        except RuntimeError:
            pass
    del bpy.types.Scene.kinesis


if __name__ == "__main__":
    stop_listening()  # the old "ghost killer": safe to press Run Script twice
    register()
