// Register-level drivers: TCA9548A mux, auto-detected 6-axis IMUs
// (ICM-45686, ICM-42688-P, MPU-6050/6500 family) and magnetometers
// (QMC6309, QMC5883L).
//
// Every IMU shares address 0x68 (or 0x69), so each node sits on its own mux
// channel; a node's magnetometer, if fitted, sits on the same channel.
//
// The drivers are templated on a Bus type providing
//     bool write(uint8_t addr, const uint8_t* data, size_t n);
//     bool read(uint8_t addr, uint8_t reg, uint8_t* out, size_t n);
//     void delayMs(uint32_t ms);
// so main.cpp plugs in Arduino's Wire and test/host plugs in a fake bus.
//
// Register values for the ICM parts follow the TDK datasheets as used by the
// SlimeVR firmware (MIT); QMC5883L values follow the QST datasheet.
#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace kinesis {

constexpr float kG = 9.80665f;
constexpr float kDeg2Rad = 0.017453292519943295f;

template <class Bus>
class Tca9548a {
public:
    Tca9548a(Bus& bus, uint8_t addr = 0x70) : bus_(bus), addr_(addr) {}
    bool select(uint8_t channel) {
        if (channel == current_) return true;
        uint8_t v = static_cast<uint8_t>(1u << channel);
        bool ok = bus_.write(addr_, &v, 1);
        current_ = ok ? channel : 0xFF;
        return ok;
    }
    // Disables all channels; returns false if the mux does not ACK.
    bool present() {
        uint8_t v = 0;
        bool ok = bus_.write(addr_, &v, 1);
        current_ = 0xFF;
        return ok;
    }

private:
    Bus& bus_;
    uint8_t addr_;
    uint8_t current_ = 0xFF;
};

struct ImuSample {
    float acc[3];   // m/s^2, sensor frame
    float gyr[3];   // rad/s, sensor frame
    float dt;       // seconds covered by this gyro sample (0 = polled, caller decides)
    bool saturated;
};

enum class ImuType : uint8_t { None = 0, Mpu6050 = 1, Icm42688 = 2, Icm45686 = 3 };

inline const char* imuName(ImuType t) {
    switch (t) {
        case ImuType::Mpu6050: return "MPU-6050";
        case ImuType::Icm42688: return "ICM-42688-P";
        case ImuType::Icm45686: return "ICM-45686";
        default: return "none";
    }
}

inline int16_t le16(const uint8_t* p) { return static_cast<int16_t>(p[0] | (p[1] << 8)); }
inline int16_t be16(const uint8_t* p) { return static_cast<int16_t>((p[0] << 8) | p[1]); }

// One driver object per bus; type and address are per node and passed in.
template <class Bus>
class Imu {
public:
    explicit Imu(Bus& bus) : bus_(bus) {}

    // Probe both addresses and every known WHO_AM_I register.
    ImuType detect(uint8_t& addrOut) {
        const uint8_t addrs[2] = {0x68, 0x69};
        for (uint8_t addr : addrs) {
            uint8_t id = 0;
            if (bus_.read(addr, 0x72, &id, 1) && id == 0xE9) { addrOut = addr; return ImuType::Icm45686; }
            if (bus_.read(addr, 0x75, &id, 1)) {
                if (id == 0x47) { addrOut = addr; return ImuType::Icm42688; }
                // genuine MPU-6050 0x68; MPU-6500 0x70; clones 0x72, 0x98
                if (id == 0x68 || id == 0x70 || id == 0x72 || id == 0x98) { addrOut = addr; return ImuType::Mpu6050; }
            }
        }
        return ImuType::None;
    }

    bool begin(ImuType t, uint8_t a) {
        switch (t) {
            case ImuType::Icm45686:
                if (!reg(a, 0x7F, 0x03)) return false;   // soft reset
                bus_.delayMs(35);
                return reg(a, 0x1C, 0x08)      // gyro +-4000 dps, 204.8 Hz
                    && reg(a, 0x1B, 0x08)      // accel +-32 g, 204.8 Hz
                    && reg(a, 0x1D, 0x5F)      // FIFO stream mode, max depth
                    && reg(a, 0x21, 0x0F)      // FIFO on: accel + gyro + hi-res
                    && reg(a, 0x10, 0x0F);     // accel + gyro low-noise mode
            case ImuType::Icm42688:
                if (!reg(a, 0x11, 0x01)) return false;   // soft reset
                bus_.delayMs(20);
                return reg(a, 0x4C, 0x00)      // FIFO count + data little-endian, count in bytes
                    && reg(a, 0x4F, 0x27)      // gyro +-1000 dps, 200 Hz
                    && reg(a, 0x50, 0x27)      // accel +-8 g, 200 Hz
                    && reg(a, 0x16, 0x40)      // FIFO stream mode
                    && reg(a, 0x5F, 0x07)      // FIFO: accel + gyro + temp
                    && reg(a, 0x4E, 0x0F);     // accel + gyro low-noise mode
            case ImuType::Mpu6050:
                return reg(a, 0x6B, 0x01)      // wake, PLL with X gyro
                    && reg(a, 0x1A, 0x03)      // DLPF 44 Hz
                    && reg(a, 0x19, 0x04)      // 1 kHz / 5 = 200 Hz
                    && reg(a, 0x1B, 0x10)      // +-1000 dps
                    && reg(a, 0x1C, 0x10);     // +-8 g
            default:
                return false;
        }
    }

    // Reads every new sample (FIFO parts can hold several) and calls
    // onSample for each, oldest first. Returns the count, or -1 on bus error.
    template <class F>
    int readAll(ImuType t, uint8_t a, F&& onSample) {
        switch (t) {
            case ImuType::Icm45686: return readIcm45(a, onSample);
            case ImuType::Icm42688: return readIcm42(a, onSample);
            case ImuType::Mpu6050: return readMpu(a, onSample);
            default: return -1;
        }
    }

    static constexpr size_t kIcm45Entry = 20;   // header + accel6 + gyro6 + temp2 + ts2 + lsb3
    static constexpr size_t kIcm42Entry = 16;   // header + accel6 + gyro6 + temp1 + ts2
    static constexpr size_t kMaxRead = 120;     // Arduino-ESP32 Wire buffer is 128 bytes

private:
    bool reg(uint8_t a, uint8_t r, uint8_t v) { uint8_t d[2] = {r, v}; return bus_.write(a, d, 2); }

    template <class F>
    int readIcm45(uint8_t a, F& onSample) {
        uint8_t c[2];
        if (!bus_.read(a, 0x12, c, 2)) return -1;
        int packets = static_cast<uint16_t>(c[0] | (c[1] << 8));
        // TDK AN-000364: reading the last frame can corrupt the FIFO; leave one.
        if (packets <= 1) return 0;
        --packets;
        const int maxPk = static_cast<int>(kMaxRead / kIcm45Entry);
        if (packets > maxPk) packets = maxPk;
        uint8_t buf[kMaxRead];
        if (!bus_.read(a, 0x14, buf, packets * kIcm45Entry)) return -1;
        constexpr float gScale = kDeg2Rad / 131.072f / 16.f;   // 20-bit, +-4000 dps
        constexpr float aScale = kG / 16384.f / 16.f;          // 20-bit, +-32 g
        int n = 0;
        for (int i = 0; i < packets; ++i) {
            const uint8_t* e = buf + i * kIcm45Entry;
            const uint8_t hdr = e[0];
            const uint8_t* lsb = e + 17;
            if (hdr & (1 << 6)) {
                for (int k = 0; k < 3; ++k) {
                    int16_t v = le16(e + 1 + 2 * k);
                    if (v != -32768) lastAcc_[k] = static_cast<float>((int32_t(v) * 16) | ((lsb[k] & 0xF0) >> 4)) * aScale;
                }
            }
            if (!(hdr & (1 << 5))) continue;
            ImuSample s{};
            s.saturated = false;
            for (int k = 0; k < 3; ++k) {
                int16_t v = le16(e + 7 + 2 * k);
                if (v == 32767 || v == -32768) s.saturated = true;
                s.gyr[k] = static_cast<float>((int32_t(v) * 16) | (lsb[k] & 0x0F)) * gScale;
                s.acc[k] = lastAcc_[k];
            }
            s.dt = 1.f / 204.8f;
            onSample(s);
            ++n;
        }
        return n;
    }

    template <class F>
    int readIcm42(uint8_t a, F& onSample) {
        uint8_t c[2];
        if (!bus_.read(a, 0x2E, c, 2)) return -1;
        size_t bytes = static_cast<uint16_t>(c[0] | (c[1] << 8));
        if (bytes > kMaxRead) bytes = kMaxRead;
        bytes -= bytes % kIcm42Entry;
        if (bytes == 0) return 0;
        uint8_t buf[kMaxRead];
        if (!bus_.read(a, 0x30, buf, bytes)) return -1;
        constexpr float gScale = kDeg2Rad / 32.8f;   // +-1000 dps
        constexpr float aScale = kG / 4096.f;        // +-8 g
        int n = 0;
        for (size_t i = 0; i < bytes; i += kIcm42Entry) {
            const uint8_t* e = buf + i;
            ImuSample s{};
            s.saturated = false;
            if (le16(e + 1) != -32768)
                for (int k = 0; k < 3; ++k) lastAcc_[k] = le16(e + 1 + 2 * k) * aScale;
            for (int k = 0; k < 3; ++k) {
                int16_t v = le16(e + 7 + 2 * k);
                if (v == 32767 || v == -32768) s.saturated = true;
                s.gyr[k] = v * gScale;
                s.acc[k] = lastAcc_[k];
            }
            s.dt = 1.f / 200.f;
            onSample(s);
            ++n;
        }
        return n;
    }

    template <class F>
    int readMpu(uint8_t a, F& onSample) {
        uint8_t b[14];
        if (!bus_.read(a, 0x3B, b, sizeof b)) return -1;
        constexpr float gScale = kDeg2Rad / 32.8f, aScale = kG / 4096.f;
        ImuSample s{};
        s.saturated = false;
        for (int k = 0; k < 7; ++k) {
            int16_t v = be16(b + 2 * k);
            if (k != 3 && (v == 32767 || v == -32768)) s.saturated = true;
            if (k < 3) s.acc[k] = v * aScale;
            if (k > 3) s.gyr[k - 4] = v * gScale;   // k == 3 is temperature
        }
        s.dt = 0.f;
        onSample(s);
        return 1;
    }

    Bus& bus_;
    float lastAcc_[3] = {0.f, 0.f, kG};
};

// ---------------------------------------------------------------- magnetometers
enum class MagType : uint8_t { None = 0, Qmc6309 = 1, Qmc5883l = 2 };

inline const char* magName(MagType t) {
    return t == MagType::Qmc6309 ? "QMC6309" : t == MagType::Qmc5883l ? "QMC5883L" : "none";
}

// Output is counts scaled to roughly gauss; the host's calibration
// (kinesis calibrate mag) supplies offset, scale and axis alignment.
template <class Bus>
class Mag {
public:
    explicit Mag(Bus& bus) : bus_(bus) {}

    MagType detect() {
        uint8_t id = 0;
        if (bus_.read(0x7C, 0x00, &id, 1) && id == 0x90) return MagType::Qmc6309;
        if (bus_.read(0x0D, 0x0D, &id, 1) && id == 0xFF) return MagType::Qmc5883l;
        return MagType::None;
    }

    bool begin(MagType t) {
        if (t == MagType::Qmc6309) {
            if (!reg(0x7C, 0x0B, 0x80) || !reg(0x7C, 0x0B, 0x00)) return false;   // soft reset
            bus_.delayMs(10);
            return reg(0x7C, 0x0B, 0x48)     // set/reset on, +-8 G, 200 Hz
                && reg(0x7C, 0x0A, 0x21);    // LP filter, 8x oversampling, normal mode
        }
        if (t == MagType::Qmc5883l) {
            if (!reg(0x0D, 0x0A, 0x80)) return false;   // soft reset
            bus_.delayMs(10);
            return reg(0x0D, 0x0B, 0x01)     // SET/RESET period (datasheet value)
                && reg(0x0D, 0x09, 0x1D);    // OSR 512, +-8 G, 200 Hz, continuous
        }
        return false;
    }

    bool read(MagType t, float out[3]) {
        uint8_t b[6];
        if (t == MagType::Qmc6309) {
            if (!bus_.read(0x7C, 0x01, b, 6)) return false;
            for (int k = 0; k < 3; ++k) out[k] = le16(b + 2 * k) / 4000.f;
            return true;
        }
        if (t == MagType::Qmc5883l) {
            if (!bus_.read(0x0D, 0x00, b, 6)) return false;
            for (int k = 0; k < 3; ++k) out[k] = le16(b + 2 * k) / 3000.f;   // 3000 LSB/G at +-8 G
            return true;
        }
        return false;
    }

private:
    bool reg(uint8_t a, uint8_t r, uint8_t v) { uint8_t d[2] = {r, v}; return bus_.write(a, d, 2); }
    Bus& bus_;
};

// Running mean/variance (Welford) - used for the boot-time gyro bias estimate.
struct Stats3 {
    int n = 0;
    double mean[3] = {0, 0, 0}, m2[3] = {0, 0, 0};
    void add(const float v[3]) {
        ++n;
        for (int i = 0; i < 3; ++i) {
            double d = v[i] - mean[i];
            mean[i] += d / n;
            m2[i] += d * (v[i] - mean[i]);
        }
    }
    double maxStd() const {
        double m = 0;
        for (int i = 0; i < 3; ++i) { double s = n > 1 ? m2[i] / (n - 1) : 0; if (s > m) m = s; }
        return std::sqrt(m);
    }
};

}  // namespace kinesis
