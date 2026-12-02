# Kinesis wire protocol v1

UDP, default port **5005**, little-endian, one datagram per sample (100 Hz).
Reference implementations: `firmware/include/kinesis_protocol.h` (C++ writer),
`host/kinesis/protocol.py` (Python encoder/decoder), `blender/kinesis_bridge.py` (decoder).
`host/tests/test_firmware_parity.py` checks that the C++ and Python byte streams are identical.

## Header (16 bytes)

| Offset | Type | Field | Notes |
|---:|---|---|---|
| 0 | u16 | magic | `0x4B4E` ("KN") |
| 2 | u8 | version | `1` |
| 3 | u8 | type | `1` QUAT, `2` RAW, `3` RAW9 |
| 4 | u32 | seq | increments per packet, used for loss counting |
| 8 | u32 | t_us | device `micros()`, wraps every ~71 min |
| 12 | u8 | node_count | records that follow |
| 13 | u8 | flags | bit0 `CALIBRATE` (T-pose now), bit1 `MAG` (at least one quaternion is magnetically referenced) |
| 14 | u16 | reserved | 0 |

## QUAT record (10 bytes), fusion done on the suit

| Offset | Type | Field |
|---:|---|---|
| 0 | u8 | node id (see `docs/hardware.md`) |
| 1 | u8 | status: 0 OK, 1 MISSING, 2 SATURATED |
| 2 | i16 ×4 | w, x, y, z in Q14 (`value / 16384`), w ≥ 0 |

q is **q_ws**: the rotation from sensor frame to the sensor filter's own world frame
(Z up). Without a magnetometer each sensor's world has its own heading; calibration fixes that.
Q14 resolution is about 0.007°.

## RAW record (26 bytes), fusion done on the PC

| Offset | Type | Field |
|---:|---|---|
| 0 | u8 | node id |
| 1 | u8 | status |
| 2 | f32 ×3 | accelerometer, m/s² (specific force: +g up at rest) |
| 14 | f32 ×3 | gyroscope, rad/s, boot bias already removed |

## RAW9 record (38 bytes), for magnetometer calibration

RAW plus `f32 ×3` magnetometer (device-calibrated when a CALMAG is stored; `kinesis calibrate mag`
clears it first so it receives raw counts).

## Command channel (UDP 5006, also Serial at 115200)

Text lines, replies go back to the sender. Implemented in `firmware/include/commands.h`
and mirrored by `kinesis.device.FakeSuit`.

| Command | Effect |
|---|---|
| `INFO` | one `NODE i imu=… mag=… acccal=0/1 magcal=0/1` line per node, then `MODE m FILTER f`, then `OK INFO` |
| `MODE QUAT\|RAW\|RAW9` | output packet type |
| `CALIBRATE` | set the CALIBRATE flag (as the BOOT button does) |
| `CALACC i bx by bz sx sy sz` | accelerometer `a = s·(raw − b)` per axis |
| `CALMAG i bx by bz a00 … a22` | magnetometer `m = A·(raw − b)` |
| `CLEARACC i`, `CLEARMAG i`, `RESETCAL i` | remove calibrations |
| `SAVE` | write calibration and mode to flash (NVS) |

Every reply starts with `OK` or `ERR`. `kinesis cmd <text>` sends one by hand.

## Sizes at 6 nodes

| Mode | Bytes/packet | Payload rate @ 100 Hz |
|---|---:|---:|
| QUAT | 76 | 7.6 kB/s |
| RAW | 172 | 17.2 kB/s |
| RAW9 | 244 | 24.4 kB/s |

## Legacy

The first prototype sent JSON, `{"Spine": [w,x,y,z], "LeftArm": [w,x,y,z]}`. Decoders detect a
leading `{` and map `Spine → Chest` and `LeftArm → LeftUpperArm`.
