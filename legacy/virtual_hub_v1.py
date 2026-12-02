import socket
import csv
import time
import json

# Network Setup: Broadcasting to localhost on port 5005
UDP_IP = "127.0.0.1"
UDP_PORT = 5005
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

csv_file = r"C:\Users\Hp\OneDrive\Documents\Kinesis\Multi_Node_Data.csv"

print(f"Virtual ESP32 Hub Booted. Broadcasting on port {UDP_PORT}...")

with open(csv_file, newline='') as csvfile:
    reader = csv.DictReader(csvfile)
    for row in reader:
        # Package the data exactly as the real ESP32 would (JSON format)
        packet = {
            "Spine": [float(row['Spine_W']), float(row['Spine_X']), float(row['Spine_Y']), float(row['Spine_Z'])],
            "LeftArm": [float(row['Arm_W']), float(row['Arm_X']), float(row['Arm_Y']), float(row['Arm_Z'])]
        }

        # Convert to bytes and fire the UDP packet
        message = json.dumps(packet).encode('utf-8')
        sock.sendto(message, (UDP_IP, UDP_PORT))

        # Simulate 100Hz hardware polling rate (10ms delay)
        time.sleep(0.01)

print("Broadcast complete.")