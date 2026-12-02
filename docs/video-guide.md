# Video & portfolio shot list

Assets in this repo you can drop straight into an edit:

| Asset | Use |
|---|---|
| `docs/img/demo.mp4` / `demo.gif` | Hook: the character waving, driven by the simulated suit |
| `docs/img/fusion_drift.png` | "Why you can't just integrate a gyro": the money chart |
| `docs/img/raw_sensor_vs_truth.png` | What cheap sensors actually output |
| `docs/img/wave_tracking.png` | Proof the filter tracks fast motion |
| v2 → v3 bridge numbers (48° → 0°) | "The bug that made my character twist" segment |
| `legacy/` | Before/after code on screen |

Suggested structure for a long-form video (~10 min):

1. **Hook (0:00).** The demo loop, then "this costs a fraction of a Rokoko suit, and I built every layer".
2. **The problem (0:40).** Accelerometers are noisy, gyros drift. Show `raw_sensor_vs_truth.png`.
3. **Digital twin (2:00).** Why simulate before buying parts: MATLAB stage 1, then the Python twin.
4. **Sensor fusion (3:30).** Madgwick in one picture (gyro predicts, gravity corrects); `fusion_drift.png`.
5. **Calibration (5:30).** The T-pose trick, and why 6-DoF yaw still drifts. Be honest about the limitation.
6. **Blender (7:00).** The local-vs-world bone bug and the chain solver; live hub demo.
7. **Firmware (8:30).** Mux, 200 Hz loop, 76-byte packets, C++/Python parity tests.
8. **Next (9:30).** Hardware build episode, 9-DoF nodes, legs.

Shorts: (a) 48° → 0° bug fix, (b) "gyro only vs fusion" drift race, (c) 76-byte packet anatomy.

Wording tip: until the hardware episode, say "simulated suit" or "digital twin" on screen, so
nobody can call the demo misleading.
