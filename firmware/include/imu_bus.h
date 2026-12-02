// Register-level drivers for the TCA9548A I2C multiplexer and the MPU6050 IMU.
//
// Every MPU6050 has the same address (0x68), so up to 8 of them hang off one
// TCA9548A, one per channel. The drivers are templated on a Bus type with
//     bool write(uint8_t addr, const uint8_t* data, size_t n);
//     bool read(uint8_t addr, uint8_t reg, uint8_t* out, size_t n);
// so main.cpp plugs in Arduino's Wire and test/host plugs in a fake bus.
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
    bool saturated;
};

template <class Bus>
class Mpu6050 {
public:
    // Register map (MPU-6000/6050 Register Map rev 4.2)
    static constexpr uint8_t SMPLRT_DIV = 0x19, CONFIG = 0x1A, GYRO_CONFIG = 0x1B,
                             ACCEL_CONFIG = 0x1C, ACCEL_XOUT_H = 0x3B, PWR_MGMT_1 = 0x6B,
                             WHO_AM_I = 0x75;
    // +-1000 dps -> 32.8 LSB/(deg/s);  +-8 g -> 4096 LSB/g
    static constexpr float kGyroScale = kDeg2Rad / 32.8f;
    static constexpr float kAccScale = kG / 4096.f;

    explicit Mpu6050(Bus& bus, uint8_t addr = 0x68) : bus_(bus), addr_(addr) {}

    bool begin() {
        uint8_t id = 0;
        if (!bus_.read(addr_, WHO_AM_I, &id, 1)) return false;
        // genuine 0x68; common clones/variants report 0x70, 0x72, 0x98
        if (id != 0x68 && id != 0x70 && id != 0x72 && id != 0x98) return false;
        return reg(PWR_MGMT_1, 0x01)       // wake, clock = PLL with X gyro
            && reg(CONFIG, 0x03)           // DLPF 44 Hz (gyro) / 42 Hz (accel)
            && reg(SMPLRT_DIV, 0x04)       // 1 kHz / (1 + 4) = 200 Hz
            && reg(GYRO_CONFIG, 0x10)      // +-1000 dps
            && reg(ACCEL_CONFIG, 0x10);    // +-8 g
    }

    bool read(ImuSample& s, const float gyroBias[3]) {
        uint8_t b[14];
        if (!bus_.read(addr_, ACCEL_XOUT_H, b, sizeof b)) return false;
        int16_t r[7];
        for (int i = 0; i < 7; ++i) r[i] = static_cast<int16_t>((b[2 * i] << 8) | b[2 * i + 1]);
        s.saturated = false;
        for (int i = 0; i < 7; ++i)
            if (i != 3 && (r[i] == 32767 || r[i] == -32768)) s.saturated = true;  // skip temperature
        for (int i = 0; i < 3; ++i) {
            s.acc[i] = r[i] * kAccScale;
            s.gyr[i] = r[4 + i] * kGyroScale - gyroBias[i];   // r[3] is temperature
        }
        return true;
    }

private:
    bool reg(uint8_t r, uint8_t v) { uint8_t d[2] = {r, v}; return bus_.write(addr_, d, 2); }
    Bus& bus_;
    uint8_t addr_;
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
