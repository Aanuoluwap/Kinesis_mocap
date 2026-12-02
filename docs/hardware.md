# Hardware: building the 6-node suit

## Bill of materials

| Qty | Part | Notes |
|---:|---|---|
| 1 | ESP32 DevKit v1 (ESP-WROOM-32) | any ESP32 with WiFi; S3 also works (change pins) |
| 1 | TCA9548A I²C multiplexer breakout | every MPU6050 shares address 0x68, so each gets its own mux channel |
| 6 | IMU breakouts, any mix of: **ICM-45686** (best), **ICM-42688-P**, or **MPU-6050** (GY-521) | auto-detected per node at boot; 7th optional for the left forearm. The MPU-6050 is end-of-life: fine for a first prototype, not for the final suit |
| 0–6 | Magnetometer breakouts: **QMC6309** or **QMC5883L** (GY-271) | optional 9-DoF heading; wire each to the same mux channel as its IMU |
| 1 | 3.7 V LiPo, 1000 mAh+, with protection | rough estimate: several hours (ESP32 WiFi TX dominates, ~150–250 mA) |
| 1 | TP4056 USB-C charger module (with protection) | |
| 1 | Slide switch | battery to ESP32 `VIN`/`5V` via the charger's output |
| 6 | Velcro straps, 30–50 mm | plus 3D-printed or cardboard sensor plates |
| — | 4-core cable (e.g. old USB or ribbon), heatshrink, JST-XH 4-pin connectors | one cable per node: 3V3, GND, SDA, SCL |

Total cost is a small fraction of a commercial suit; price it with your local suppliers.

## Wiring

```
            ESP32 DevKit                    TCA9548A                     MPU6050 × 6
         ┌──────────────┐               ┌───────────┐
   3V3 ──┤ 3V3          │──── 3V3 ──────┤ VIN       │ SDn/SCn ──────── SDA/SCL (node n)
   GND ──┤ GND          │──── GND ──────┤ GND       │ 3V3, GND ─────── VCC, GND (all nodes)
         │ GPIO21 (SDA) │──── SDA ──────┤ SDA       │
         │ GPIO22 (SCL) │──── SCL ──────┤ SCL       │ A0 A1 A2 → GND  (address 0x70)
         │ GPIO0 (BOOT) │ ← calibrate button (already on the board)
         │ GPIO2        │ → status LED (on-board)
         └──────────────┘               └───────────┘
```

| Node id | Body segment | Mux channel | Mixamo bone |
|---:|---|---:|---|
| 0 | Hips (sacrum) | 0 | `mixamorig:Hips` |
| 1 | Chest (sternum) | 1 | `mixamorig:Spine2` |
| 2 | Head (back of headband) | 2 | `mixamorig:Head` |
| 3 | Left upper arm | 3 | `mixamorig:LeftArm` |
| 4 | Right upper arm | 4 | `mixamorig:RightArm` |
| 5 | Right forearm | 5 | `mixamorig:RightForeArm` |
| 6 | Left forearm *(optional)* | 6 | `mixamorig:LeftForeArm` |

Tips
* Keep each I²C run under ~1 m at 400 kHz; for long runs drop `kI2cHz` to 100 kHz in `config.h`.
  GY-521 boards carry their own pull-ups and each sits alone on its mux channel, so no resistor
  changes are needed.
* Put the ESP32, mux and battery in a pouch on the lower back, next to the hips sensor.

### IMU choice

| Part | Why | Notes |
|---|---|---|
| ICM-45686 | lowest drift with temperature, 20-bit data, used by SlimeVR v1.2 | often out of stock; FIFO read, 204.8 Hz |
| ICM-42688-P | very low gyro noise | FIFO read, 200 Hz |
| MPU-6050 | cheap, everywhere | end-of-life, highest bias; register read, 200 Hz |

All three connect identically (VCC 3.3 V, GND, SDA, SCL). If a board has an AD0 pin, either address
(0x68 / 0x69) works. Check the serial monitor at boot: each node prints the part it found.

### Magnetometer (optional, 9-DoF)

A magnetometer removes the slow heading (yaw) drift of 6-DoF fusion. Glue it **rigidly** to its IMU
board, in any orientation: `kinesis calibrate mag` measures the rotation between the two from the gyro.
Keep it away from the battery, the ESP32's antenna and steel buckles.
The QMC6309 settings follow SlimeVR's driver. The QMC5883L settings follow the QST datasheet and are
**not yet verified on hardware**: if `kinesis cmd INFO` shows the magnetometer but readings stay
constant, check the GY-271 is a QMC5883L and not an older HMC5883L (address 0x1E, unsupported).

## Calibration (once per node, stored on the suit)

```bash
kinesis cmd INFO                 # what was detected, which calibrations exist
kinesis calibrate accel          # six still poses per node, 2 s each
kinesis calibrate mag            # 40 s of slow figure-eights, away from metal
```

Both commands save to the ESP32's flash. Gyro bias needs no tool: it is measured at every boot and
then tracked continuously by VQF. Maths and checks: [calibration.md](calibration.md).

## Strapping convention (matters for calibration)

Calibration (see [calibration.md](calibration.md)) removes any **tilt** of the sensor on the
body exactly, but assumes the **yaw** (rotation around the vertical, in the T-pose) follows this
convention to within a few degrees:

| Segment | Sensor X axis points… | Sensor Z axis points… |
|---|---|---|
| Hips, chest, head | to the wearer's **left** | **up** |
| Left upper arm / forearm | along the arm **towards the hand** | **up** (in T-pose) |
| Right upper arm / forearm | along the arm **towards the hand** | **up** (in T-pose) |

The axes are printed on the GY-521 silkscreen. A sensor turned 90° about its own Z axis breaks
heading for that segment; a sensor that is merely tilted on a curved forearm is fine.

## Firmware

```bash
cd firmware
cp include/secrets.example.h include/secrets.h
#   KINESIS_WIFI_SSID ""  -> the suit makes its own hotspot "Kinesis-Suit" (password kinesis123)
#   KINESIS_TARGET_IP     -> your PC's IP, or 255.255.255.255 to broadcast
pio run -t upload
pio device monitor        # shows which nodes answered, WiFi, packet counters
```

Boot sequence: the LED blinks fast for about 2 s. **Stand still**, because it is measuring gyro
bias, and it retries if anyone moves. Then the LED stays solid. Stand in a **T-pose facing the
direction the character should face**, press **BOOT** to calibrate, and start performing.

`config.h` options: `kFilter` (VQF or Madgwick), `kUseMag`, `kNodeCount = 7` adds the left forearm.
The output mode is switched at runtime: `kinesis cmd MODE RAW` streams raw IMU data so fusion runs on
the PC (useful for comparing filters on real data); `MODE QUAT` returns to on-suit fusion.

## PC side

* Same LAN (or join `Kinesis-Suit`). Allow Blender / Python through the firewall on UDP 5005.
* `kinesis listen` prints packet rate and loss. Check it before blaming the maths.
