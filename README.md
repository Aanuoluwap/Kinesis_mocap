# Kinesis — low-cost inertial motion capture

**ESP32 + MPU6050 IMUs → sensor fusion → live Mixamo character in Blender.**
Kinesis is a locally engineered alternative to commercial inertial suits (Rokoko, Xsens),
built from parts you can buy anywhere, with every layer written from first principles:
register-level IMU drivers, a Madgwick filter in C++ and Python, a calibration model,
a binary UDP protocol and a Blender add-on that solves the bone chain correctly.

![Kinesis demo: simulated 6-node suit driving a Mixamo rig](docs/img/demo.gif)

> **Status (v0.3):** the full pipeline runs end-to-end against a physics-based *digital twin*
> of the suit (realistic gyro bias/drift, accelerometer noise and motion, strap misalignment).
> Firmware is written and unit-tested on the PC; the first hardware build is next.
> Everything below marked *simulated* is measured on the digital twin, not on a person.

---

## How it works

```mermaid
flowchart LR
    subgraph Suit["Suit (ESP32)"]
        IMU["6× MPU6050<br/>200 Hz"] -->|I²C via TCA9548A| FW["Gyro bias cal<br/>Madgwick per node"]
    end
    FW -->|"WiFi UDP · Kinesis v1<br/>76 B @ 100 Hz"| BR
    TWIN["Digital twin<br/>kinesis hub"] -.->|same packets| BR
    subgraph PC
        BR["Blender bridge<br/>T-pose calibration<br/>chain solver"] --> RIG["Mixamo rig<br/>live / record"]
        BR --> REC["kinesis listen<br/>CSV + BVH"]
    end
```

| Layer | Where | What it does |
|---|---|---|
| Firmware | [`firmware/`](firmware) | Reads 6–8 MPU6050s through a TCA9548A mux, removes gyro bias at boot, fuses each node, streams binary UDP. Hotspot mode if no WiFi. |
| Protocol | [`docs/protocol.md`](docs/protocol.md) | 16-byte header + 10 B/node quaternions (Q14) or 26 B/node raw. Calibrate flag from the suit's button. |
| Host | [`host/kinesis/`](host/kinesis) | Quaternion maths, Madgwick/Mahony filters, digital twin, calibration, UDP hub/recorder, BVH export, benchmark. NumPy only. |
| Blender | [`blender/kinesis_bridge.py`](blender/kinesis_bridge.py) | Add-on: live drive, T-pose calibrate, record to Action, import takes, spine/neck distribution. |
| MATLAB | [`matlab/`](matlab) | The original Stage-1 proof of concept (`imuSensor` + `ahrsfilter`). |

## Results (simulated)

**Raw gyros drift; fusion holds tilt.** 120-second session, 6 nodes, MPU6050-class noise
(±0.02 rad/s bias, bias random walk, accelerometer noise plus the real linear acceleration of each strap point):

![Orientation error vs time](docs/img/fusion_drift.png)

| Estimator | Mean RMSE | Error after 120 s |
|---|---:|---:|
| Gyro only (raw) | 77.8° | 136° |
| Gyro + boot bias removal | 16.9° | 31.7° |
| Mahony 6-DoF | 5.8° | 9.7° |
| Madgwick 6-DoF | 6.7° | 11.7° |
| **Madgwick 9-DoF** | **1.3°** | **1.8°** |

What this says, honestly: with accelerometer correction, 6-DoF fusion keeps roll and pitch bounded,
but **yaw is unobservable without a magnetometer**, so the bias random walk slowly rotates each
segment about vertical. On a 6-DoF suit, re-calibrate (T-pose + button) every minute or two;
the 9-DoF path (MPU9250/ICM-20948) removes the problem. Full per-node numbers: [`docs/benchmark.md`](docs/benchmark.md).

![Elbow tracking during a wave](docs/img/wave_tracking.png)

**Fixing the Blender bridge.** The v2 prototype wrote world-space sensor quaternions straight into
Blender's *local* pose channels. On the same choreography the bones ended up **48° off on average
(178° worst case)**. v3 solves the hierarchy (`basis = rest_rel⁻¹ · parent_pose⁻¹ · target`) and
matches the ground-truth bone orientations to **0.000°** (verified headless with `bpy`).

## Quick start (no hardware needed)

```bash
cd host
pip install -e ".[dev]"
pytest                                  # 20 tests: maths, protocol, firmware C++ parity
kinesis bench --out ../docs/img         # regenerate the plots above
```

**Live in Blender**
1. Blender ≥ 3.6 → *Edit › Preferences › Add-ons › Install…* → `blender/kinesis_bridge.py`.
2. Open `blender/Kinesis_Demo.blend` (or any scene with a Mixamo rig). Press **N › Kinesis › Start**.
3. In a terminal: `kinesis hub --loop`. The virtual suit stands in a T-pose, presses
   "calibrate" at 1 s, then waves, twists and nods.
4. **Record** → **Stop & Save** writes an Action. Or bake a file: `kinesis sim --take take.csv` → *Import Take CSV*.

**Record / export without Blender**
```bash
kinesis listen --record take.csv --bvh take.bvh     # then run the hub or the suit
```

## Build the suit

Parts, wiring, strap orientation and flashing: **[`docs/hardware.md`](docs/hardware.md)**.

```bash
cd firmware
cp include/secrets.example.h include/secrets.h     # WiFi, or leave blank for hotspot mode
pio run -t upload && pio device monitor
```

## Repository layout

```
firmware/            ESP32 PlatformIO project
  include/           madgwick.h, imu_bus.h (MPU6050 + TCA9548A), kinesis_protocol.h, config.h
  src/main.cpp       200 Hz sample/fuse loop, 100 Hz UDP, boot bias cal, calibrate button
  test/host/         PC unit tests + Arduino stubs (compile-check main.cpp without a board)
host/kinesis/        Python package + `kinesis` CLI
blender/             kinesis_bridge.py add-on, Kinesis_Demo.blend
matlab/              original MATLAB digital twin (Stage 1)
legacy/              v1 virtual hub, v2 bridge (kept for the write-up)
docs/                protocol, hardware, calibration maths, benchmark, video shot list
data/                MATLAB-generated takes
```

## Roadmap

- [x] Digital twin, fusion benchmark, calibration model
- [x] Firmware (6-DoF, QUAT + RAW modes), PC-tested
- [x] Blender add-on v3 (correct chain solve, record, import), BVH export
- [ ] First hardware build: 6 × MPU6050, measured latency and packet loss
- [ ] 9-DoF nodes (ICM-20948) + magnetic-disturbance rejection
- [ ] Lower body (10 nodes) and foot-contact hip translation
- [ ] Error-state Kalman filter benchmark against Madgwick

## License

MIT, see [LICENSE](LICENSE).
