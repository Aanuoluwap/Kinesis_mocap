# Hardware: building the 6-node suit

## Bill of materials

| Qty | Part | Notes |
|---:|---|---|
| 1 | ESP32 DevKit v1 (ESP-WROOM-32) | any ESP32 with WiFi; S3 also works (change pins) |
| 1 | TCA9548A I²C multiplexer breakout | every MPU6050 shares address 0x68, so each gets its own mux channel |
| 6 | MPU6050 (GY-521) breakouts | 7th optional for the left forearm; clones with WHO_AM_I 0x70/0x72/0x98 are accepted |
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

`config.h` options: `kMode = Mode::Raw` streams raw IMU data so the fusion runs on the PC
(useful for comparing filters on real data); `kNodeCount = 7` adds the left forearm.

## PC side

* Same LAN (or join `Kinesis-Suit`). Allow Blender / Python through the firewall on UDP 5005.
* `kinesis listen` prints packet rate and loss. Check it before blaming the maths.
