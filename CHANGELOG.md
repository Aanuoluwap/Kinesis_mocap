# Changelog

## Unreleased

- `kinesis calibrate setup`: magnetometer first, then explains the accelerometer trade-offs and
  lets the user run or skip that step (`--with-accel` / `--skip-accel`).
- `kinesis marker` and `kinesis validate` are marked experimental in the CLI help, README and
  `docs/validation.md`: tested on synthetic video only until the first hardware build.

## v0.4.0 (2026-12-02)

Driven by the research review in `docs/research.md`.

**Fusion**
- VQF (Laidig & Seel 2023) is the default filter on the suit and the host; Madgwick kept for comparison.
  Simulated mean error 6.7° → 3.2° (6-DoF), 1.2° with a magnetometer.
- Vendored VQF C++ in `firmware/lib/vqf`; C++ vs Python parity tests in double and in the ESP32's float build.

**Hardware**
- Per-node auto-detection of ICM-45686, ICM-42688-P and MPU-6050 (FIFO readers for the ICM parts).
- Optional magnetometer per node: QMC6309 or QMC5883L, same mux channel.
- New RAW9 packet type; FLAG_MAG on QUAT packets referenced to a magnetometer.
- Text command channel (UDP 5006 + Serial): INFO, MODE, CALIBRATE, CALACC, CALMAG, CLEAR*, SAVE; calibration stored in NVS.

**Tools**
- `kinesis calibrate accel` (six-face Gauss–Newton fit) and `kinesis calibrate mag` (gyro-aided fit that also
  recovers magnetometer-to-IMU misalignment; ellipsoid fallback).
- `kinesis listen --vmc HOST:PORT` streams the VMC protocol (VSeeFace, Unity, Warudo, …).
- `kinesis validate` + `kinesis marker`: measure real accuracy and drift against a phone-filmed ArUco marker.
- `kinesis fakesuit`: software suit with the firmware's packets and commands, and miscalibrated sensors.
- `kinesis cmd` sends commands by hand; `kinesis hub --mag --filter vqf|madgwick`.
- `kinesis listen --record-sensors` saves raw sensor orientations.

**Blender bridge 3.1**: decodes RAW9 packets.

**Tests**: 20 → 40 (calibration, device link end to end, VMC, validation, firmware drivers on a fake I²C bus).

## v0.3.0

First complete pipeline: firmware, protocol, digital twin, Madgwick/Mahony, Blender bridge v3, BVH export.
