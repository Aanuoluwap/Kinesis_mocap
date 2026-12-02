// Device configuration + text command protocol (UDP port 5006 and Serial).
// Portable: no Arduino dependency, unit-tested on the PC (test/host).
//
// Commands, one per line, replies start with "OK" or "ERR":
//   INFO                          node table: IMU, magnetometer, calibration state
//   MODE QUAT|RAW|RAW9            output mode
//   CALIBRATE                     send the T-pose flag (same as the BOOT button)
//   CALACC <id> bx by bz sx sy sz accelerometer: a = s * (raw - b)    (per axis)
//   CALMAG <id> bx by bz a00 a01 a02 a10 a11 a12 a20 a21 a22
//                                 magnetometer: m = A * (raw - b)
//   RESETCAL <id>                 clear both calibrations of a node
//   CLEARACC <id> / CLEARMAG <id> clear one of them (calibration tools do this first)
//   SAVE                          write calibration + mode to flash
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace kinesis {

enum class OutMode : uint8_t { Quat = 0, Raw = 1, Raw9 = 2 };

struct NodeCal {
    bool accValid = false, magValid = false;
    float accB[3] = {0, 0, 0}, accS[3] = {1, 1, 1};
    float magB[3] = {0, 0, 0};
    float magA[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};

    void applyAcc(float a[3]) const {
        if (!accValid) return;
        for (int i = 0; i < 3; ++i) a[i] = accS[i] * (a[i] - accB[i]);
    }
    void applyMag(float m[3]) const {
        if (!magValid) return;
        float d[3] = {m[0] - magB[0], m[1] - magB[1], m[2] - magB[2]};
        for (int r = 0; r < 3; ++r) m[r] = magA[3 * r] * d[0] + magA[3 * r + 1] * d[1] + magA[3 * r + 2] * d[2];
    }
};

constexpr int kCfgNodes = 8;
constexpr uint32_t kCfgMagic = 0x4B4E4331;   // "KNC1": bump when the layout changes

struct DeviceConfig {
    uint32_t magic = kCfgMagic;
    OutMode mode = OutMode::Quat;
    NodeCal cal[kCfgNodes];
};

enum class CmdAction : uint8_t { None, Info, Save, Calibrate, ModeChanged, Error };

namespace detail {
inline bool parseFloats(char*& p, float* out, int n) {
    for (int i = 0; i < n; ++i) {
        char* end = nullptr;
        out[i] = std::strtof(p, &end);
        if (end == p) return false;
        p = end;
    }
    return true;
}
inline bool parseId(char*& p, int& id) {
    char* end = nullptr;
    long v = std::strtol(p, &end, 10);
    if (end == p || v < 0 || v >= kCfgNodes) return false;
    id = static_cast<int>(v);
    p = end;
    return true;
}
}  // namespace detail

// Applies `line` to cfg. Writes a one-line reply. The caller performs the
// side effects named by the returned action (print info, save, flag a T-pose).
inline CmdAction handleCommand(const char* line, DeviceConfig& cfg, char* reply, size_t replyLen) {
    char buf[256];
    std::strncpy(buf, line, sizeof buf - 1);
    buf[sizeof buf - 1] = 0;
    for (char* c = buf; *c; ++c) if (*c == '\r' || *c == '\n') *c = 0;
    char* p = buf;
    while (*p == ' ') ++p;
    auto is = [&](const char* kw) {
        size_t n = std::strlen(kw);
        if (std::strncmp(p, kw, n) == 0 && (p[n] == 0 || p[n] == ' ')) { p += n; return true; }
        return false;
    };
    auto err = [&](const char* why) { std::snprintf(reply, replyLen, "ERR %s", why); return CmdAction::Error; };

    if (*p == 0) { reply[0] = 0; return CmdAction::None; }
    if (is("INFO")) { std::snprintf(reply, replyLen, "OK INFO"); return CmdAction::Info; }
    if (is("SAVE")) { std::snprintf(reply, replyLen, "OK SAVE"); return CmdAction::Save; }
    if (is("CALIBRATE")) { std::snprintf(reply, replyLen, "OK CALIBRATE"); return CmdAction::Calibrate; }
    if (is("MODE")) {
        while (*p == ' ') ++p;
        if (is("QUAT")) cfg.mode = OutMode::Quat;
        else if (is("RAW9")) cfg.mode = OutMode::Raw9;
        else if (is("RAW")) cfg.mode = OutMode::Raw;
        else return err("mode must be QUAT, RAW or RAW9");
        std::snprintf(reply, replyLen, "OK MODE %d", static_cast<int>(cfg.mode));
        return CmdAction::ModeChanged;
    }
    if (is("CALACC")) {
        int id; float v[6];
        if (!detail::parseId(p, id) || !detail::parseFloats(p, v, 6)) return err("usage: CALACC id bx by bz sx sy sz");
        NodeCal& c = cfg.cal[id];
        for (int i = 0; i < 3; ++i) { c.accB[i] = v[i]; c.accS[i] = v[3 + i]; }
        c.accValid = true;
        std::snprintf(reply, replyLen, "OK CALACC %d", id);
        return CmdAction::None;
    }
    if (is("CALMAG")) {
        int id; float v[12];
        if (!detail::parseId(p, id) || !detail::parseFloats(p, v, 12)) return err("usage: CALMAG id bx by bz a00..a22");
        NodeCal& c = cfg.cal[id];
        for (int i = 0; i < 3; ++i) c.magB[i] = v[i];
        for (int i = 0; i < 9; ++i) c.magA[i] = v[3 + i];
        c.magValid = true;
        std::snprintf(reply, replyLen, "OK CALMAG %d", id);
        return CmdAction::None;
    }
    if (is("CLEARACC") || is("CLEARMAG")) {
        const bool acc = std::strncmp(buf + (p - buf) - 8, "CLEARACC", 8) == 0;
        int id;
        if (!detail::parseId(p, id)) return err("usage: CLEARACC|CLEARMAG id");
        NodeCal& c = cfg.cal[id];
        if (acc) { NodeCal d; c.accValid = false; std::memcpy(c.accB, d.accB, sizeof d.accB); std::memcpy(c.accS, d.accS, sizeof d.accS); }
        else { NodeCal d; c.magValid = false; std::memcpy(c.magB, d.magB, sizeof d.magB); std::memcpy(c.magA, d.magA, sizeof d.magA); }
        std::snprintf(reply, replyLen, "OK %s %d", acc ? "CLEARACC" : "CLEARMAG", id);
        return CmdAction::None;
    }
    if (is("RESETCAL")) {
        int id;
        if (!detail::parseId(p, id)) return err("usage: RESETCAL id");
        cfg.cal[id] = NodeCal{};
        std::snprintf(reply, replyLen, "OK RESETCAL %d", id);
        return CmdAction::None;
    }
    return err("unknown command");
}

}  // namespace kinesis
