// PC-side tests for the firmware's portable headers (no ESP32 needed).
//   g++ -std=c++17 -O2 -I../../include test_host.cpp -o test_host
//   ./test_host selftest                 -> driver/protocol unit tests
//   ./test_host madgwick in.csv          -> run filter over "gx,gy,gz,ax,ay,az" rows, print quats
//   ./test_host packet                   -> print a reference QUAT + RAW packet as hex
// host/tests/test_firmware_parity.py drives the last two and compares with Python.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <vector>

#include "imu_bus.h"
#include "kinesis_protocol.h"
#include "madgwick.h"

using namespace kinesis;

// Fake I2C bus: one mux at 0x70 and one MPU6050 per channel, each with a register file.
struct FakeBus {
    int channel = -1;
    std::map<int, std::map<uint8_t, uint8_t>> regs;  // channel -> reg -> value
    std::vector<int> present;
    bool write(uint8_t addr, const uint8_t* d, size_t n) {
        if (addr == 0x70) {
            channel = -1;
            for (int c = 0; c < 8; ++c) if (d[0] == (1 << c)) channel = c;
            return true;
        }
        if (addr != 0x68 || !has()) return false;
        if (n == 2) regs[channel][d[0]] = d[1];
        return true;
    }
    bool read(uint8_t addr, uint8_t reg, uint8_t* out, size_t n) {
        if (addr != 0x68 || !has()) return false;
        for (size_t i = 0; i < n; ++i) out[i] = regs[channel][reg + i];
        return true;
    }
    bool has() { for (int c : present) if (c == channel) return true; return false; }
    void setRaw(int ch, const int16_t r[7]) {
        for (int i = 0; i < 7; ++i) {
            regs[ch][0x3B + 2 * i] = (uint16_t)r[i] >> 8;
            regs[ch][0x3C + 2 * i] = (uint16_t)r[i] & 0xFF;
        }
    }
};

static int selftest() {
    FakeBus bus;
    bus.present = {0, 2};
    bus.regs[0][0x75] = 0x68;
    bus.regs[2][0x75] = 0x70;  // clone id
    Tca9548a<FakeBus> mux(bus);
    Mpu6050<FakeBus> imu(bus);
    assert(mux.present());
    assert(mux.select(0) && imu.begin());
    assert(bus.regs[0][0x1B] == 0x10 && bus.regs[0][0x1C] == 0x10 && bus.regs[0][0x6B] == 0x01);
    assert(mux.select(1) && !imu.begin());          // nothing on channel 1
    assert(mux.select(2) && imu.begin());           // clone accepted

    // 1 g on Z, 90 deg/s on X, -32768 saturation on gyro Z
    const int16_t raw[7] = {0, 0, 4096, 0, (int16_t)std::lround(90 * 32.8), 0, -32768};
    bus.setRaw(2, raw);
    float bias[3] = {0.f, 0.f, 0.f};
    ImuSample s;
    assert(imu.read(s, bias));
    assert(std::fabs(s.acc[2] - kG) < 1e-4f);
    assert(std::fabs(s.gyr[0] - 90 * kDeg2Rad) < 1e-3f);
    assert(s.saturated);

    Stats3 st;
    for (int i = 0; i < 100; ++i) { float v[3] = {0.01f, -0.02f, (i % 2) ? 0.1f : -0.1f}; st.add(v); }
    assert(std::fabs(st.mean[0] - 0.01) < 1e-6 && std::fabs(st.maxStd() - 0.1005) < 1e-3);

    // Filter converges to a static tilt
    Madgwick f(0.2f);
    const float ax = 0.f, ay = std::sin(0.5f) * kG, az = std::cos(0.5f) * kG;  // roll 0.5 rad
    for (int i = 0; i < 2000; ++i) f.update(0, 0, 0, ax, ay, az, 0.01f);
    const Quat& q = f.q();
    assert(std::fabs(2 * std::atan2(q.x, q.w) - 0.5f) < 2e-3f);

    // Packet layout
    uint8_t buf[kMaxPacket];
    PacketWriter w(buf, sizeof buf);
    w.begin(kTypeQuat, 7, 1234, kFlagCalibrate);
    w.addQuat(3, kStatusOk, -1.f, 0.f, 0.f, 0.f);
    size_t n = w.finish();
    assert(n == kHeaderSize + kQuatRecSize);
    assert(buf[0] == 0x4E && buf[1] == 0x4B && buf[2] == 1 && buf[3] == 1 && buf[12] == 1 && buf[13] == kFlagCalibrate);
    assert(buf[16] == 3 && (int16_t)(buf[18] | buf[19] << 8) > 16000);  // sign flipped to +w
    uint8_t tiny[8];
    PacketWriter w2(tiny, sizeof tiny);
    w2.begin(kTypeQuat, 0, 0, 0);
    assert(w2.finish() == 0);  // overflow detected
    std::puts("selftest: all firmware unit tests passed");
    return 0;
}

static int madgwick(const char* path) {
    FILE* fp = std::fopen(path, "r");
    if (!fp) return 2;
    Madgwick f(0.05f);
    float g[3], a[3];
    bool first = true;
    while (std::fscanf(fp, "%f,%f,%f,%f,%f,%f", &g[0], &g[1], &g[2], &a[0], &a[1], &a[2]) == 6) {
        if (first) { f.initFromAccel(a[0], a[1], a[2]); first = false; }
        f.update(g[0], g[1], g[2], a[0], a[1], a[2], 0.01f);
        const Quat& q = f.q();
        std::printf("%.7f,%.7f,%.7f,%.7f\n", q.w, q.x, q.y, q.z);
    }
    std::fclose(fp);
    return 0;
}

static int packet() {
    uint8_t buf[kMaxPacket];
    PacketWriter w(buf, sizeof buf);
    w.begin(kTypeQuat, 42, 123456, kFlagCalibrate);
    w.addQuat(0, kStatusOk, 1, 0, 0, 0);
    w.addQuat(4, kStatusSaturated, 0.5f, -0.5f, 0.5f, -0.5f);
    size_t n = w.finish();
    for (size_t i = 0; i < n; ++i) std::printf("%02x", buf[i]);
    std::puts("");
    const float acc[3] = {0.1f, -9.81f, 0.25f}, gyr[3] = {1.5f, 0.f, -0.003f};
    w.begin(kTypeRaw, 43, 7, 0);
    w.addRaw(5, kStatusOk, acc, gyr);
    n = w.finish();
    for (size_t i = 0; i < n; ++i) std::printf("%02x", buf[i]);
    std::puts("");
    return 0;
}

int main(int argc, char** argv) {
    if (argc >= 2 && !std::strcmp(argv[1], "selftest")) return selftest();
    if (argc >= 3 && !std::strcmp(argv[1], "madgwick")) return madgwick(argv[2]);
    if (argc >= 2 && !std::strcmp(argv[1], "packet")) return packet();
    std::fprintf(stderr, "usage: test_host selftest | madgwick file.csv | packet\n");
    return 1;
}
