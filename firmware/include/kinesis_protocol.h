// Kinesis wire protocol v1 - must match host/kinesis/protocol.py and docs/protocol.md.
// Little-endian on the wire (the ESP32 is little-endian, but we serialise
// byte-by-byte anyway so the code is portable and testable on any host).
#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace kinesis {

constexpr uint16_t kMagic = 0x4B4E;  // 'KN'
constexpr uint8_t kVersion = 1;
constexpr uint8_t kTypeQuat = 1;
constexpr uint8_t kTypeRaw = 2;
constexpr uint8_t kTypeRaw9 = 3;   // RAW + magnetometer
constexpr uint8_t kFlagCalibrate = 0x01;
constexpr uint8_t kFlagMag = 0x02;
constexpr uint8_t kStatusOk = 0, kStatusMissing = 1, kStatusSaturated = 2;
constexpr size_t kHeaderSize = 16, kQuatRecSize = 10, kRawRecSize = 26, kRaw9RecSize = 38;
constexpr size_t kMaxNodes = 8;
constexpr size_t kMaxPacket = kHeaderSize + kMaxNodes * kRaw9RecSize;

class PacketWriter {
public:
    PacketWriter(uint8_t* buf, size_t cap) : buf_(buf), cap_(cap) {}

    void begin(uint8_t type, uint32_t seq, uint32_t tUs, uint8_t flags) {
        len_ = 0; count_ = 0;
        u16(kMagic); u8(kVersion); u8(type); u32(seq); u32(tUs);
        u8(0);       // node_count, patched in finish()
        u8(flags); u16(0);
    }

    void addQuat(uint8_t id, uint8_t status, float w, float x, float y, float z) {
        if (w < 0) { w = -w; x = -x; y = -y; z = -z; }  // canonical hemisphere
        u8(id); u8(status);
        i16(q14(w)); i16(q14(x)); i16(q14(y)); i16(q14(z));
        ++count_;
    }

    void addRaw(uint8_t id, uint8_t status, const float acc[3], const float gyr[3]) {
        u8(id); u8(status);
        for (int i = 0; i < 3; ++i) f32(acc[i]);
        for (int i = 0; i < 3; ++i) f32(gyr[i]);
        ++count_;
    }

    void addRaw9(uint8_t id, uint8_t status, const float acc[3], const float gyr[3], const float mag[3]) {
        u8(id); u8(status);
        for (int i = 0; i < 3; ++i) f32(acc[i]);
        for (int i = 0; i < 3; ++i) f32(gyr[i]);
        for (int i = 0; i < 3; ++i) f32(mag[i]);
        ++count_;
    }

    size_t finish() {
        if (len_ > 12) buf_[12] = count_;  // node_count lives at byte 12
        return ok_ ? len_ : 0;
    }

private:
    static int16_t q14(float v) {
        if (v > 1.f) v = 1.f;
        if (v < -1.f) v = -1.f;
        return static_cast<int16_t>(std::lround(v * 16384.f * 0.99994f));
    }
    void put(uint8_t b) { if (len_ < cap_) buf_[len_++] = b; else ok_ = false; }
    void u8(uint8_t v) { put(v); }
    void u16(uint16_t v) { put(v & 0xFF); put(v >> 8); }
    void i16(int16_t v) { u16(static_cast<uint16_t>(v)); }
    void u32(uint32_t v) { for (int i = 0; i < 4; ++i) put((v >> (8 * i)) & 0xFF); }
    void f32(float f) { uint32_t u; std::memcpy(&u, &f, 4); u32(u); }

    uint8_t* buf_;
    size_t cap_, len_ = 0;
    uint8_t count_ = 0;
    bool ok_ = true;
};

}  // namespace kinesis
