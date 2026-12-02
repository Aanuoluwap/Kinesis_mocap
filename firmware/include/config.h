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
constexpr float kBeta = 0.05f;        // Madgwick gain (same as host benchmark)

// --- output --------------------------------------------------------------------
// QUAT: fusion on the ESP32, 76-byte packets.  RAW: fusion on the PC, 172 bytes.
enum class Mode : uint8_t { Quat, Raw };
constexpr Mode kMode = Mode::Quat;
constexpr uint16_t kUdpPort = 5005;

// --- boot gyro calibration -----------------------------------------------------
constexpr uint16_t kBiasSamples = 400;     // 2 s at 200 Hz
constexpr float kStillGyroStd = 0.02f;     // rad/s; above this the wearer was moving -> retry

}  // namespace cfg
