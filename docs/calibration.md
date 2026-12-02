# Calibration: from "where the sensor points" to "where the bone points"

Notation: `q_ab` rotates vectors from frame *b* to frame *a*. World is Z-up and the character faces −Y
(Blender's front view). Every segment frame is defined to equal the world frame while the
actor holds a **T-pose**, so a segment orientation `q_wseg` simply means "rotation since T-pose".

## Model

For node *i*, the IMU filter reports

```
q_ws,i(t) = W_i · q_wseg,i(t) · M_i
```

* **W_i**: offset between this sensor's filter world and the shared world. Accelerometers
  fix "down", so for a 6-DoF IMU this is an *unknown rotation about vertical*, different
  for every sensor (each filter starts with its own heading = 0).
* **M_i**: how the sensor is strapped onto the segment. It is never exact on a real body.

## T-pose capture

With `q_wseg = I`, the reading is `q_cal = W_i · M_i`. One pose cannot separate W and M, so we use the
strapping convention (`docs/hardware.md`) as a prior, `M_nom`:

```
W_i = twist_z( q_cal · M_nom⁻¹ )          vertical (swing–twist) part only
M_i = W_i⁻¹ · q_cal                        everything else, exactly
q_wseg(t) = W_i⁻¹ · q_ws(t) · M_i⁻¹
```

Properties (all unit-tested in `host/tests/test_core.py`):

* Exact at the T-pose by construction.
* **Exact at all times when the strap error is a pure tilt**: a swing `E` about a horizontal axis
  leaves the z-twist of `W·E` equal to `W`.
* For a general strap error, the result is wrong only by the strap's yaw error plus a second-order
  term (< 2.5° for 12° pitch + 12° roll).

The Blender bridge applies the same maths in `make_calibration()`; `kinesis listen` uses
`kinesis.calibration`.

## Segment → Blender bone

The rig's rest pose is a T-pose, so the bone should end up at
`R_world(b) = q_wseg · R_rest,world(b)`. Pose channels are local, so the bridge walks the hierarchy
from parent to child:

```
R_arm(b)    = R_obj⁻¹ · q_wseg · R_obj · Rest_arm(b)                 armature space
basis(b)    = (Rest_arm(parent)⁻¹ · Rest_arm(b))⁻¹ · R_arm(parent)⁻¹ · R_arm(b)
```

Untracked bones in between (Spine, Spine1, Neck) keep their rest offset, or with *Spread spine/neck*
on they each take an equal slerp share of the hips→chest and chest→head rotation, which looks far
more natural than one stiff joint.

## Practical notes

* Stand still during boot (gyro bias), then T-pose, then press calibrate. Order matters.
* 6-DoF heading drifts at roughly the residual gyro bias (a few °/min on MPU6050). Re-calibrate between takes.
* Metal desks and laptop chargers distort magnetometers; for the 9-DoF build, calibrate away from them.

## Sensor calibration (v0.4)

Three corrections are applied on the suit before fusion, all stored in flash:

| What | Model | Tool | Why it matters |
|---|---|---|---|
| Gyro bias | `w − b_g` | automatic: 2 s at boot, then VQF tracks it online (rest + motion) | bias is the main source of heading drift |
| Accelerometer (optional) | `a = s ∘ (a_raw − b_a)` | `kinesis calibrate accel` | a tilted "down" corrupts roll/pitch of every segment |
| Magnetometer (needed for 9-DoF) | `m = A (m_raw − b_m)` | `kinesis calibrate mag` | hard/soft iron and board misalignment bend the heading reference |

`kinesis calibrate setup` runs the magnetometer step, then explains the accelerometer trade-off
and asks whether to run it (`--with-accel` or `--skip-accel` answers without asking; with no
terminal it is skipped).

**Should you run the accelerometer step?** It takes about 2 minutes per sensor.

| | Run it | Skip it |
|---|---|---|
| Tilt (roll, pitch) | bias and scale removed: "down" is exact | factory values: each 0.01 g of bias tilts "down" ≈ 0.6° |
| Best for | clinic angle measurements, slow precise moves, long takes, MPU-6050 boards | animation and live avatars on ICM-45686 / ICM-42688-P |
| Heading | unchanged (set by the magnetometer and gyro) | unchanged |

Skipping is safe and reversible: run `kinesis calibrate accel` later and it is saved on the suit.

**Accelerometer.** Six still poses (each face up). Gauss–Newton fits per-axis bias and scale so
that `|s ∘ (a_i − b)| = g` for every pose, starting from the min/max of each axis. The faces do not
need to be exact; the residual (printed) should be under ~0.05 m/s².

**Magnetometer, gyro-aided.** In the sensor frame the Earth field obeys `ṁ = −ω × m`. Substituting
the calibrated field gives an equation that is linear in the unknowns:

```latex
A\,\dot m_{raw} + \omega \times (A\,m_{raw} - c) = 0, \qquad c = A\,b
```

Stacking three rows per sample and taking the smallest singular vector of the 12-column system gives
`A` and `c` up to scale; `b = A⁻¹c`, and the scale is set so `|m| = 1` on average. Unlike the classic
ellipsoid fit (which can only produce a symmetric `A`), this recovers the **rotation between the
magnetometer and the gyro axes**, so a separate magnetometer board can be glued on any way round.
With little rotation in the recording the tool falls back to the ellipsoid fit. The printed "field
spread" (std of `|m|` after calibration) should be under 3%; more means metal nearby.

Tested in `host/tests/test_calib.py` (12° misalignment recovered to under 1° median) and end to
end over UDP against FakeSuit in `host/tests/test_device.py`.
