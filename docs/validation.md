# Validation: measuring real accuracy with a phone

> **Experimental.** `kinesis marker` and `kinesis validate` are tested against synthetic video and simulated
> sensors only. They have not yet been run on a real suit, so expect to tune the time-sync window and marker
> size on the first hardware build. Report problems as GitHub issues.

The benchmark numbers in this repo come from the digital twin. This is how to measure the same
quantities on real hardware for about the cost of a printout.

## What you need

- One Kinesis node (IMU, plus magnetometer if testing 9-DoF) and the suit electronics.
- A printed ArUco marker: `kinesis marker --out marker.png`, printed flat on stiff card.
- A rigid plate (wood, acrylic) with the marker and the node glued on, so they cannot move relative to each other.
- A phone on a tripod, ideally locked to 30 or 60 fps and fixed focus.

## Procedure

1. Measure the black square's side with a ruler, e.g. 0.05 m.
2. Start recording the suit: `kinesis listen --record-sensors take.csv`.
3. Start the phone video, then move the plate by hand: tilts, turns and pauses, 1–5 minutes, keeping the
   marker in view. Include a few quick turns: they make time-sync unambiguous.
4. Stop both, copy the video to the PC, then:

```bash
pip install -e "host[validate]"
kinesis validate --video clip.mp4 --take take.csv --node 0 --marker-size 0.05 --fov 70
```

`--fov` is the phone's horizontal field of view (typical main cameras 65–75°). For better
numbers, calibrate the camera with OpenCV and pass `--calib camera.npz` (with `K` and `dist`).

## What it computes

1. Marker orientation in every frame (OpenCV ArUco + `solvePnP`, IPPE square solver).
2. **Time sync**: video and suit clocks are unrelated, so it cross-correlates angular speed from both
   streams, then refines the lag to 2 ms by minimising the aligned error.
3. **Frame alignment**: `q_cam←marker = A · q_imu · B` with two unknown constant rotations, solved
   by alternating quaternion averaging over the first 20 s.
4. **Error over time** after that: RMSE, median, 95th percentile, and **drift in °/min** (line fit).

Outputs in `validation/`: `summary.json`, `error.csv`, `error.png`.

## Caveats

- The marker has its own error: about 1° at arm's length with a phone, more at grazing angles
  ([Siaw et al., 2023](https://espace.curtin.edu.au/handle/20.500.11937/97915?show=full) report 0.83° RMS
  at 120 cm). Keep the marker within ±60° of facing the camera.
- Motion blur breaks detection. Good light and short exposure help more than resolution.
- The test is tested too: `host/tests/test_validate.py` renders a synthetic marker video with known
  poses and checks recovery, and checks lag, alignment and drift on synthetic streams.
