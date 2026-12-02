# Kinesis Live Bridge V2 (prototype) - recovered from Blender_Integration.blend.
# Superseded by blender/kinesis_bridge.py (v3). Kept for history: it writes
# world-space quaternions straight into local pose channels, which is the bug
# v3 fixes (mean 48 deg bone error on the benchmark choreography).
import bpy
import socket
import json

UDP_IP = "127.0.0.1"
UDP_PORT = 5005
armature_name = "Armature"

# --- 1. THE GHOST KILLER (CLEANUP) ---
# If we hit 'Run Script' twice, close the old socket and stop the old timer
if 'kinesis_sock' in globals():
    try:
        globals()['kinesis_sock'].close()
        print("Closed previous network socket.")
    except Exception:
        pass
if 'kinesis_timer' in globals():
    if bpy.app.timers.is_registered(globals()['kinesis_timer']):
        bpy.app.timers.unregister(globals()['kinesis_timer'])
        print("Stopped previous background listener.")
# --- 2. NETWORK SETUP ---
# Create the socket globally so we can find it next time
global kinesis_sock
kinesis_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
# Tell Windows it's okay to reuse this address if it gets stuck
kinesis_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
kinesis_sock.bind((UDP_IP, UDP_PORT))
kinesis_sock.setblocking(False)
# --- 3. BIOMECHANICAL SOLVER ---
def apply_live_data(data):
    obj = bpy.data.objects.get(armature_name)
    if not obj: return
    bone_mapping = {
        "Spine": "mixamorig:Spine",
        "LeftArm": "mixamorig:LeftArm"
    }
    
    for packet_bone, quat in data.items():
        if packet_bone in bone_mapping:
            blender_bone = bone_mapping[packet_bone]
            pbone = obj.pose.bones.get(blender_bone)
            
            if pbone:
                pbone.rotation_mode = 'QUATERNION'
                pbone.rotation_quaternion = quat
# --- 4. THE BACKGROUND LISTENER ---
def kinesis_background_task():
    try:
        while True:
            # Read from our global socket
            data, addr = kinesis_sock.recvfrom(1024)
            parsed_data = json.loads(data.decode('utf-8'))
            apply_live_data(parsed_data)
    except BlockingIOError:
        pass # No new data, just wait
    return 0.016 # Loop again in ~16ms (60 FPS)
# Register the timer globally so we can kill it later
global kinesis_timer
kinesis_timer = kinesis_background_task
bpy.app.timers.register(kinesis_timer)
print(f"Kinesis Bridge Active. Listening securely on Port {UDP_PORT}...")
