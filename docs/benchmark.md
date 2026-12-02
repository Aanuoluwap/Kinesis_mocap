# Fusion benchmark (digital twin)

Reproduce: `cd host && kinesis bench --out ../docs/img --duration 120`

**Setup.** Scripted 14 s upper-body performance (T-pose → left arm down → right arm up and wave →
torso twist, head look-around and nod → T-pose), looped for 120 s at 100 Hz. Six nodes. Per sensor:
gyro white noise 0.01 rad/s, constant bias ±0.02 rad/s, bias random walk 5×10⁻⁴ rad/s/√s,
accelerometer noise 0.08 m/s² plus the true linear acceleration of the strap point, strap
misalignment ±12° tilt / ±3° yaw. Calibration at t = 1 s from the T-pose. Error is the full 3-D
angle between estimated and true segment orientation.

## RMSE per node (degrees)

| Estimator | Hips | Chest | Head | LeftUpperArm | RightUpperArm | RightForeArm | Mean | Final (deg) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Gyro only (raw) | 99.71 | 89.12 | 86.66 | 53.30 | 89.59 | 48.29 | 77.78 | 136.28 |
| Gyro + boot bias | 30.22 | 16.27 | 14.16 | 6.81 | 22.91 | 10.73 | 16.85 | 31.67 |
| Mahony 6-DoF | 6.67 | 2.26 | 8.40 | 2.26 | 7.53 | 7.65 | 5.80 | 9.65 |
| Madgwick 6-DoF | 6.65 | 2.19 | 10.02 | 2.47 | 14.85 | 3.91 | 6.68 | 11.65 |
| Madgwick 9-DoF | 0.33 | 0.38 | 0.46 | 1.51 | 1.58 | 3.47 | 1.29 | 1.80 |
| VQF 6-DoF | 0.81 | 0.88 | 1.75 | 1.95 | 8.21 | 5.63 | 3.20 | 4.76 |
| VQF 9-DoF | 0.58 | 0.57 | 0.60 | 1.01 | 1.54 | 2.92 | 1.20 | 1.62 |

![RMSE by node](img/fusion_rmse_by_node.png)

## What the data says

* **Dead reckoning is unusable.** Raw gyro integration drifts past 90° within a minute.
  Removing the boot-measured bias helps, but the random walk still accumulates.
* **Accelerometer correction bounds tilt.** Madgwick and Mahony 6-DoF stay within a few degrees in
  roll and pitch. Their error grows slowly in **yaw only**, which no accelerometer can observe.
* **A magnetometer closes the loop.** 9-DoF Madgwick stays under 2° for the whole session. Its
  error is periodic, not growing: the peaks are fast arm motions, where linear acceleration is
  mistaken for gravity.
* **VQF halves 6-DoF error** (3.2° vs 6.7° mean, 4.8° vs 11.7° after 2 minutes), mainly through its
  online gyro-bias estimation. The choreography returns to a still T-pose every 14 s, which VQF's
  rest detection uses; non-stop takes will drift faster. VQF is the suit's default from v0.4.
* With a magnetometer, VQF 9-DoF is the most accurate overall (1.2° mean), slightly ahead of
  Madgwick 9-DoF and with smaller error swings during fast arm moves.
* Mahony's integral term soaks up some residual bias, so it is slightly better than Madgwick at
  this gain.

## The problem, visualised

![Raw sensor vs truth](img/raw_sensor_vs_truth.png)

## Original MATLAB stage-1 results

The first proof of concept used MATLAB's `imuSensor` and `ahrsfilter` (see `matlab/`):

![MATLAB gyro noise](img/matlab_gyro_noise.png)
![MATLAB fusion](img/matlab_fusion_efficacy.png)
