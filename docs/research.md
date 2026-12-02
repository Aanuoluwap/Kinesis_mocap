# Research summary behind v0.4

A literature and market review (December 2026) shaped this release. Key findings, with sources:

| Finding | Consequence in v0.4 | Source |
|---|---|---|
| TDK lists the MPU-6050 as end-of-life | ICM-45686 and ICM-42688-P drivers; MPU-6050 kept for prototypes | [TDK](https://invensense.tdk.com/?p=559) |
| SlimeVR's community ranks the ICM-45686 and LSM6DSV best, the MPU-6050 last | ICM-45686 recommended | [SlimeVR IMU comparison](https://docs.slimevr.dev/diy/imu-comparison.html) |
| VQF beats Madgwick and Mahony on the BROAD benchmark (≈2.1° vs 5.1° vs 7.5°) and estimates gyro bias online | VQF is the default filter on suit and host | [Laidig & Seel 2023](https://cris.fau.de/publications/284485551), [BROAD results](https://docs.rs/uf-ahrs) |
| SlimeVR moved its trackers to VQF and dropped Madgwick/Mahony | same direction | [SlimeVR v1.2](https://www.crowdsupply.com/slimevr/slimevr-full-body-tracker/updates/announcing-slimevr-version-1-2), [releases](https://github.com/SlimeVR/SlimeVR-Tracker-ESP/releases) |
| Heading drift is unobservable without a magnetometer; indoor fields are disturbed | 9-DoF option with VQF's disturbance rejection and a calibration tool | [Laidig et al. 2019](https://www.cris.fau.de/publications/253665908/) |
| Hard/soft-iron calibration is standard; ellipsoid fits cannot fix rotation | gyro-aided magnetometer fit | [MathWorks](https://ch.mathworks.com/help/nav/ug/magnetometer-calibration.html) |
| A phone + marker setup can validate IMUs to under 1° | `kinesis validate` | [Siaw et al. 2023](https://espace.curtin.edu.au/handle/20.500.11937/97915?show=full) |
| The VMC protocol is spoken by VSeeFace, MocapForAll and Blender add-ons | `kinesis listen --vmc` | [VMC Link](https://extensions.blender.org/add-ons/vmc-link/), [MocapForAll](https://akiya-research-institute.github.io/MocapForAll-Manual/en) |

Deferred: a sparse full-body mode with learned pose models (TransPose, PIP), which needs the
head/pelvis/wrists/lower-legs layout and a licence check; an Unreal Live Link source; per-node wireless.
