// Kinesis suit configuration. WiFi credentials live in secrets.h (git-ignored);
// copy secrets.example.h to secrets.h and fill it in.
#pragma once
#include <cstdint>

#if __has_include("secrets.h")
#include "secrets.h"
#else
#include "secrets.example.h"
#endif

namespace cfg {

// --- body nodes -------------------------------------------------------------
// Node id i is wired to TCA9548A channel kChannel[i]. Ids match
// host/kinesis/skeleton.py: 0 Hips, 1 Chest, 2 Head, 3 LeftUpperArm,
// 4 RightUpperArm, 5 RightForeArm, 6 LeftForeArm (optional).
constexpr uint8_t kNodeCount = 6;
constexpr uint8_t kChannel[8] = {0, 1, 2, 3, 4, 5, 6, 7};

// --- pins (ESP32 DevKit v1) ----------------------------------------------------
constexpr int kPinSda = 21;
constexpr int kPinScl = 22;
constexpr int kPinLed = 2;         // on-board blue LED
constexpr int kPinCalButton = 0;   // BOOT button: press while in T-pose to calibrate
constexpr uint32_t kI2cHz = 400000;

// --- timing --------------------------------------------------------------------
constexpr uint32_t kSampleHz = 200;   // IMU read + fusion
constexpr uint32_t kSendHz = 100;     // UDP packets
constexpr float kBeta = 0.05f;        // Madgwick gain (only when kFilter == Filter::Madgwick)

// --- fusion --------------------------------------------------------------------
// VQF (Laidig & Seel 2023): online gyro-bias estimation, magnetic disturbance
// rejection, 6-D and 9-D output. Madgwick is kept for comparison videos.
enum class Filter : uint8_t { Vqf, Madgwick };
constexpr Filter kFilter = Filter::Vqf;
// Use the magnetometer for heading when a node has one AND it is calibrated.
constexpr bool kUseMag = true;

// --- output --------------------------------------------------------------------
// Default output mode (changeable at runtime: `MODE QUAT|RAW|RAW9`, saved with SAVE).
// QUAT: fusion on the ESP32, 76-byte packets.  RAW: fusion on the PC, 172 bytes.
// RAW9: RAW + magnetometer, used by `kinesis calibrate mag`.
constexpr uint16_t kUdpPort = 5005;   // data, suit -> PC
constexpr uint16_t kCmdPort = 5006;   // commands, PC -> suit (replies go back to the sender)

// --- boot gyro calibration -----------------------------------------------------
constexpr uint16_t kBiasSamples = 400;     // 2 s at 200 Hz
constexpr float kStillGyroStd = 0.02f;     // rad/s; above this the wearer was moving -> retry

}  // namespace cfg
