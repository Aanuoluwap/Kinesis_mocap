# Kinesis — low-cost inertial motion capture

**ESP32 + IMUs → VQF sensor fusion → live Mixamo character in Blender, Unity or any VMC app.**
Kinesis is a locally engineered alternative to commercial inertial suits (Rokoko, Xsens),
built from parts you can buy anywhere, with every layer written and tested from first principles:
register-level IMU drivers, on-device fusion, sensor calibration, a binary UDP protocol and a
Blender add-on that solves the bone chain correctly.

![Kinesis demo: simulated 6-node suit driving a Mixamo rig](docs/img/demo.gif)

> **Status (v0.4):** the full pipeline runs end-to-end against a physics-based *digital twin*
> of the suit and against `kinesis fakesuit`, a software suit that speaks the real firmware's
> protocol and commands. The firmware compiles and is unit-tested on the PC; the first hardware
> build is next. Numbers marked *simulated* are measured on the digital twin, not on a person.

---

## How it works

```mermaid
flowchart LR
    subgraph Suit["Suit (ESP32)"]
        IMU["6–8 nodes, auto-detected<br/>ICM-45686 / ICM-42688-P / MPU-6050<br/>+ optional magnetometer"] -->|I²C via TCA9548A| FW["Calibration<br/>VQF fusion per node"]
    end
    FW -->|"WiFi UDP 5005 · Kinesis v1<br/>76 B @ 100 Hz"| BR
    PC2["kinesis calibrate / cmd"] -->|"UDP 5006 · text commands"| FW
    TWIN["Digital twin · FakeSuit"] -.->|same packets| BR
    subgraph PC
        BR["Blender bridge<br/>T-pose calibration<br/>chain solver"] --> RIG["Mixamo rig<br/>live / record"]
        L["kinesis listen"] --> REC["CSV · BVH"]
        L --> VMC["VMC → VSeeFace, Unity, Warudo"]
    end
```

| Layer | Where | What it does |
|---|---|---|
| Firmware | [`firmware/`](firmware) | Auto-detects each node's IMU and magnetometer, applies stored calibration, fuses with VQF, streams binary UDP, takes commands. Hotspot mode if no WiFi. |
| Protocol | [`docs/protocol.md`](docs/protocol.md) | 16-byte header + 10 B/node quaternions (Q14), or RAW / RAW9 sensor data; text command channel. |
| Host | [`host/kinesis/`](host/kinesis) | Fusion (VQF, Madgwick, Mahony), digital twin, calibration fits, UDP hub/recorder, BVH, VMC output, ArUco validation, FakeSuit. |
| Blender | [`blender/kinesis_bridge.py`](blender/kinesis_bridge.py) | Add-on: live drive, T-pose calibrate, record to Action, import takes, spine/neck distribution. |
| MATLAB | [`matlab/`](matlab) | The original Stage-1 proof of concept (`imuSensor` + `ahrsfilter`). |

## Results (simulated)

**Fusion choice matters more than anything else.** 120-second session, 6 nodes, MPU6050-class noise
(±0.02 rad/s bias, bias random walk, accelerometer noise plus the real linear acceleration of each strap point):

![Orientation error vs time](docs/img/fusion_drift.png)

| Estimator | Mean RMSE | Error after 120 s |
|---|---:|---:|
| Gyro only (raw) | 77.8° | 136° |
| Madgwick 6-DoF (v0.3 default) | 6.7° | 11.7° |
| **VQF 6-DoF (v0.4 default)** | **3.2°** | **4.8°** |
| Madgwick 9-DoF | 1.3° | 1.8° |
| **VQF 9-DoF** | **1.2°** | **1.6°** |

VQF's online bias estimation halves 6-DoF drift. The choreography pauses in a T-pose every 14 s,
which its rest detection uses; real performers pause too, but long non-stop takes will drift faster.
Heading is still unobservable without a magnetometer, so the 9-DoF path (a QMC6309 or QMC5883L per node,
calibrated with `kinesis calibrate mag`) is what keeps every segment under 2°.
Full per-node numbers: [`docs/benchmark.md`](docs/benchmark.md).

**Fixing the Blender bridge.** The v2 prototype wrote world-space sensor quaternions straight into
Blender's *local* pose channels: bones were **48° off on average (178° worst case)**. v3 solves the
hierarchy and matches ground truth to **0.000°**; end-to-end through the bridge the simulated suit
now tracks within 0.6° mean, 1.8° max (verified headless with `bpy`).

## Quick start (no hardware needed)

```bash
cd host
pip install -e ".[dev]"
pytest                                  # 41 tests: maths, protocol, calibration, VMC, validation, C++ parity
kinesis bench --out ../docs/img         # regenerate the plots above
```

**Live in Blender**
1. Blender ≥ 3.6 → *Edit › Preferences › Add-ons › Install…* → `blender/kinesis_bridge.py`.
2. Open `blender/Kinesis_Demo.blend` (or any scene with a Mixamo rig). Press **N › Kinesis › Start**.
3. In a terminal: `kinesis hub --loop` (add `--mag` for 9-DoF). The virtual suit stands in a T-pose,
   presses "calibrate" at 1 s, then waves, twists and nods.
4. **Record** → **Stop & Save** writes an Action. Or bake a file: `kinesis sim --take take.csv` → *Import Take CSV*.

**VSeeFace / Unity / any VMC receiver**
```bash
kinesis listen --vmc 127.0.0.1:39539        # then run the hub or the suit
```

**Try the calibration tools without a suit**
```bash
kinesis fakesuit                            # a software suit with badly calibrated sensors
kinesis cmd INFO
kinesis calibrate mag --seconds 15          # FakeSuit tumbles itself; a real suit you turn by hand
```

**Record / export**
```bash
kinesis listen --record take.csv --bvh take.bvh --record-sensors sensors.csv
```

## Build the suit

Parts, wiring, strap orientation, calibration and flashing: **[`docs/hardware.md`](docs/hardware.md)**.
Measuring real accuracy with a phone and a printed marker: **[`docs/validation.md`](docs/validation.md)** (experimental: tested on synthetic video only, not yet on a real suit).

```bash
cd firmware
cp include/secrets.example.h include/secrets.h     # WiFi, or leave blank for hotspot mode
pio run -t upload && pio device monitor
kinesis calibrate setup    # magnetometer, then asks about the optional accelerometer step; saved on the suit
```

## Repository layout

```
firmware/            ESP32 PlatformIO project
  include/           imu_bus.h (mux, ICM-45686, ICM-42688-P, MPU-6050, QMC6309, QMC5883L),
                     commands.h, kinesis_protocol.h, madgwick.h, config.h
  lib/vqf/           VQF orientation filter (vendored, MIT)
  src/main.cpp       200 Hz sample/fuse loop, 100 Hz UDP, command channel, NVS calibration
  test/host/         PC unit tests (fake I²C bus) + Arduino stubs (compile-check main.cpp)
host/kinesis/        Python package + `kinesis` CLI
blender/             kinesis_bridge.py add-on, Kinesis_Demo.blend
matlab/              original MATLAB digital twin (Stage 1)
legacy/              v1 virtual hub, v2 bridge (kept for the write-up)
docs/                protocol, hardware, calibration, validation, benchmark, video shot list
data/                MATLAB-generated takes
```

## Roadmap

- [x] Digital twin, fusion benchmark, calibration model
- [x] Firmware, protocol, Blender add-on v3, BVH export (v0.3)
- [x] VQF fusion, ICM-45686 / ICM-42688-P drivers, 9-DoF, calibration tools, VMC, validation rig (v0.4; the rig is experimental until the first hardware build)
- [ ] First hardware build: 6 nodes, measured latency, packet loss and drift against the marker rig
- [ ] Sparse full-body mode (head, pelvis, wrists, lower legs) with a learned pose model
- [ ] Lower body (10 nodes) and foot-contact hip translation
- [ ] Unreal Live Link source

## Credits

- **[SlimeVR](https://github.com/SlimeVR)** — the open-source VR full-body tracker project. Kinesis's v0.4 sensor
  choices and the ICM-45686 / ICM-42688-P FIFO register setup follow their MIT-licensed firmware and their community IMU testing.
- **[VQF](https://github.com/dlaidig/vqf)** by Daniel Laidig and Thomas Seel (MIT), vendored in `firmware/lib/vqf`
  and used through the `vqf` Python package.
- The research behind v0.4's decisions is summarised in [`docs/research.md`](docs/research.md).

## License

MIT, see [LICENSE](LICENSE).
