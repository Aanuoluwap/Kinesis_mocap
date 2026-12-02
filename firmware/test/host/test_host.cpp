// PC-side tests for the firmware's portable code (no ESP32 needed).
//   g++ -std=c++17 -O2 -I../../include -I../../lib/vqf test_host.cpp ../../lib/vqf/vqf.cpp -o test_host
//   ./test_host selftest                 -> driver / protocol / command unit tests
//   ./test_host madgwick in.csv          -> Madgwick over "gx,gy,gz,ax,ay,az" rows, print quats
//   ./test_host vqf in.csv [mag]         -> VQF over "gx,gy,gz,ax,ay,az[,mx,my,mz]" rows (dt 0.01)
//   ./test_host packet                   -> reference QUAT, RAW and RAW9 packets as hex
// host/tests/test_firmware_parity.py drives the last three and compares with Python.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <utility>
#include <vector>

#include "commands.h"
#include "imu_bus.h"
#include "kinesis_protocol.h"
#include "madgwick.h"
#include "vqf.hpp"

using namespace kinesis;

#define CHECK(...) do { if (!(__VA_ARGS__)) { std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #__VA_ARGS__); return 1; } } while (0)

// Fake I2C bus: a mux at 0x70; behind each channel, devices keyed by address,
// each a register file. Reads of a FIFO data register stream from a queue.
struct FakeBus {
    int channel = -1;
    std::map<std::pair<int, int>, std::map<uint8_t, uint8_t>> regs;   // (channel, addr) -> reg -> value
    std::map<std::pair<int, int>, std::pair<uint8_t, std::vector<uint8_t>>> fifo;  // (ch, addr) -> (data reg, bytes)
    bool write(uint8_t addr, const uint8_t* d, size_t n) {
        if (addr == 0x70) {
            channel = -1;
            for (int c = 0; c < 8; ++c) if (d[0] == (1 << c)) channel = c;
            return true;
        }
        auto key = std::make_pair(channel, int(addr));
        if (!regs.count(key)) return false;
        if (n == 2) regs[key][d[0]] = d[1];
        return true;
    }
    bool read(uint8_t addr, uint8_t reg, uint8_t* out, size_t n) {
        auto key = std::make_pair(channel, int(addr));
        if (!regs.count(key)) return false;
        auto f = fifo.find(key);
        if (f != fifo.end() && f->second.first == reg) {
            auto& q = f->second.second;
            for (size_t i = 0; i < n; ++i) out[i] = i < q.size() ? q[i] : 0;
            q.erase(q.begin(), q.begin() + std::min(n, q.size()));
            return true;
        }
        for (size_t i = 0; i < n; ++i) out[i] = regs[key][static_cast<uint8_t>(reg + i)];
        return true;
    }
    void delayMs(uint32_t) {}
    void put16le(int ch, int addr, uint8_t reg, uint16_t v) { regs[{ch, addr}][reg] = v & 0xFF; regs[{ch, addr}][reg + 1] = v >> 8; }
};

static void le(std::vector<uint8_t>& b, int16_t v) { b.push_back(uint16_t(v) & 0xFF); b.push_back(uint16_t(v) >> 8); }

static int testDrivers() {
    FakeBus bus;
    Tca9548a<FakeBus> mux(bus);
    Imu<FakeBus> imu(bus);
    Mag<FakeBus> mag(bus);
    CHECK(mux.present());

    // ch0: MPU-6050; ch1: ICM-42688-P at 0x69; ch2: ICM-45686 + QMC6309; ch3: nothing; ch4: MPU + QMC5883L
    bus.regs[{0, 0x68}][0x75] = 0x68;
    bus.regs[{1, 0x69}][0x75] = 0x47;
    bus.regs[{2, 0x68}][0x72] = 0xE9;
    bus.regs[{2, 0x7C}][0x00] = 0x90;
    bus.regs[{4, 0x68}][0x75] = 0x98;
    bus.regs[{4, 0x0D}][0x0D] = 0xFF;

    uint8_t a = 0;
    CHECK(mux.select(0) && imu.detect(a) == ImuType::Mpu6050 && a == 0x68 && imu.begin(ImuType::Mpu6050, a));
    CHECK(bus.regs[{0, 0x68}][0x1B] == 0x10 && bus.regs[{0, 0x68}][0x6B] == 0x01);
    CHECK(mux.select(1) && imu.detect(a) == ImuType::Icm42688 && a == 0x69 && imu.begin(ImuType::Icm42688, a));
    CHECK(bus.regs[{1, 0x69}][0x4F] == 0x27 && bus.regs[{1, 0x69}][0x4E] == 0x0F);
    CHECK(mux.select(2) && imu.detect(a) == ImuType::Icm45686 && imu.begin(ImuType::Icm45686, a));
    CHECK(bus.regs[{2, 0x68}][0x1C] == 0x08 && bus.regs[{2, 0x68}][0x21] == 0x0F);
    CHECK(mag.detect() == MagType::Qmc6309 && mag.begin(MagType::Qmc6309));
    CHECK(bus.regs[{2, 0x7C}][0x0B] == 0x48);
    CHECK(mux.select(3) && imu.detect(a) == ImuType::None && mag.detect() == MagType::None);
    CHECK(mux.select(4) && imu.detect(a) == ImuType::Mpu6050 && mag.detect() == MagType::Qmc5883l);
    CHECK(mag.begin(MagType::Qmc5883l) && bus.regs[{4, 0x0D}][0x09] == 0x1D);

    // MPU-6050 big-endian sample: 1 g on Z, 90 deg/s on X, saturated gyro Z
    {
        const int16_t raw[7] = {0, 0, 4096, 0, int16_t(std::lround(90 * 32.8)), 0, -32768};
        for (int i = 0; i < 7; ++i) { bus.regs[{0, 0x68}][0x3B + 2 * i] = uint16_t(raw[i]) >> 8; bus.regs[{0, 0x68}][0x3C + 2 * i] = uint16_t(raw[i]) & 0xFF; }
        CHECK(mux.select(0));
        int calls = 0;
        CHECK(imu.readAll(ImuType::Mpu6050, 0x68, [&](ImuSample& s) {
            ++calls;
            assert(std::fabs(s.acc[2] - kG) < 1e-4f && std::fabs(s.gyr[0] - 90 * kDeg2Rad) < 1e-3f && s.saturated && s.dt == 0.f);
        }) == 1 && calls == 1);
    }
    // ICM-42688 FIFO: 3 entries (16 B each), 1 g on Z, 45 deg/s on Y; second entry has no accel
    {
        std::vector<uint8_t> f;
        for (int e = 0; e < 3; ++e) {
            f.push_back(0x68);
            int16_t az = e == 1 ? -32768 : 4096;
            le(f, e == 1 ? -32768 : 0); le(f, 0); le(f, az);
            le(f, 0); le(f, int16_t(std::lround(45 * 32.8))); le(f, 0);
            f.push_back(0); le(f, 0);
        }
        bus.put16le(1, 0x69, 0x2E, uint16_t(f.size()));
        bus.fifo[{1, 0x69}] = {0x30, f};
        CHECK(mux.select(1));
        int calls = 0;
        CHECK(imu.readAll(ImuType::Icm42688, 0x69, [&](ImuSample& s) {
            ++calls;
            assert(std::fabs(s.acc[2] - kG) < 1e-3f);   // missing accel holds the previous value
            assert(std::fabs(s.gyr[1] - 45 * kDeg2Rad) < 1e-3f && std::fabs(s.dt - 0.005f) < 1e-6f);
        }) == 3 && calls == 3);
    }
    // ICM-45686 FIFO: 4 packets in the FIFO -> driver reads 3 (TDK AN-000364), 20-bit hi-res values
    {
        std::vector<uint8_t> f;
        for (int e = 0; e < 4; ++e) {
            f.push_back(0x60 | 0x08);                     // accel + gyro + hi-res header bits
            // accel 1 g on Z: 20-bit 16384*16 = 262144 -> high 16 bits 16384, lsb nibble 0
            le(f, 0); le(f, 0); le(f, 16384);
            // gyro -100 deg/s on Z: 20-bit value -100*131.072*16 = -209715.2 -> -209715
            const int32_t g20 = -209715;
            le(f, 0); le(f, 0); le(f, int16_t(g20 >> 4));
            le(f, 0); le(f, 0);                           // temp, timestamp
            f.push_back(0); f.push_back(0); f.push_back(uint8_t(g20 & 0xF));   // lsb: accel hi nibble, gyro lo nibble
        }
        bus.put16le(2, 0x68, 0x12, 4);
        bus.fifo[{2, 0x68}] = {0x14, f};
        CHECK(mux.select(2));
        int calls = 0;
        CHECK(imu.readAll(ImuType::Icm45686, 0x68, [&](ImuSample& s) {
            ++calls;
            assert(std::fabs(s.acc[2] - kG) < 1e-3f);
            assert(std::fabs(s.gyr[2] - (-100 * kDeg2Rad)) < 1e-4f && std::fabs(s.dt - 1 / 204.8f) < 1e-6f);
        }) == 3 && calls == 3);
    }
    // magnetometers: little-endian counts
    {
        uint8_t* r = &bus.regs[{2, 0x7C}][0x01];
        (void)r;
        bus.put16le(2, 0x7C, 0x01, 4000); bus.put16le(2, 0x7C, 0x03, uint16_t(-2000)); bus.put16le(2, 0x7C, 0x05, 0);
        float m[3];
        CHECK(mux.select(2) && mag.read(MagType::Qmc6309, m));
        CHECK(std::fabs(m[0] - 1.f) < 1e-6f && std::fabs(m[1] + 0.5f) < 1e-6f);
        bus.put16le(4, 0x0D, 0x00, 3000);
        CHECK(mux.select(4) && mag.read(MagType::Qmc5883l, m) && std::fabs(m[0] - 1.f) < 1e-6f);
    }
    Stats3 st;
    for (int i = 0; i < 100; ++i) { float v[3] = {0.01f, -0.02f, (i % 2) ? 0.1f : -0.1f}; st.add(v); }
    CHECK(std::fabs(st.mean[0] - 0.01) < 1e-6 && std::fabs(st.maxStd() - 0.1005) < 1e-3);
    return 0;
}

static int testCommands() {
    DeviceConfig cfg;
    char r[96];
    CHECK(handleCommand("INFO", cfg, r, sizeof r) == CmdAction::Info);
    CHECK(handleCommand("MODE RAW9\n", cfg, r, sizeof r) == CmdAction::ModeChanged && cfg.mode == OutMode::Raw9);
    CHECK(handleCommand("MODE RAW", cfg, r, sizeof r) == CmdAction::ModeChanged && cfg.mode == OutMode::Raw);
    CHECK(handleCommand("MODE QUAT", cfg, r, sizeof r) == CmdAction::ModeChanged && cfg.mode == OutMode::Quat);
    CHECK(handleCommand("MODE FAST", cfg, r, sizeof r) == CmdAction::Error && std::strncmp(r, "ERR", 3) == 0);
    CHECK(handleCommand("CALACC 3 0.1 -0.2 0.3 1.01 0.99 1.0", cfg, r, sizeof r) == CmdAction::None);
    CHECK(cfg.cal[3].accValid && std::fabs(cfg.cal[3].accB[1] + 0.2f) < 1e-6f && std::fabs(cfg.cal[3].accS[0] - 1.01f) < 1e-6f);
    float a[3] = {1.1f, 0.8f, 0.3f};
    cfg.cal[3].applyAcc(a);
    CHECK(std::fabs(a[0] - 1.01f) < 1e-5f && std::fabs(a[1] - 0.99f) < 1e-5f && std::fabs(a[2]) < 1e-6f);
    CHECK(handleCommand("CALMAG 1 0.5 0 0  0 -1 0  1 0 0  0 0 2", cfg, r, sizeof r) == CmdAction::None);
    float m[3] = {1.5f, 2.f, 3.f};
    cfg.cal[1].applyMag(m);   // d = (1, 2, 3) -> (-2, 1, 6)
    CHECK(std::fabs(m[0] + 2.f) < 1e-6f && std::fabs(m[1] - 1.f) < 1e-6f && std::fabs(m[2] - 6.f) < 1e-6f);
    CHECK(handleCommand("CALMAG 9 0 0 0 1 0 0 0 1 0 0 0 1", cfg, r, sizeof r) == CmdAction::Error);   // bad id
    CHECK(handleCommand("CALACC 2 1 2", cfg, r, sizeof r) == CmdAction::Error);                      // too few
    CHECK(handleCommand("CALMAG 3 0 0 0 1 0 0 0 1 0 0 0 1", cfg, r, sizeof r) == CmdAction::None && cfg.cal[3].magValid);
    CHECK(handleCommand("CLEARMAG 3", cfg, r, sizeof r) == CmdAction::None && !cfg.cal[3].magValid && cfg.cal[3].accValid);
    CHECK(handleCommand("CLEARACC 3", cfg, r, sizeof r) == CmdAction::None && !cfg.cal[3].accValid && cfg.cal[3].accS[0] == 1.f);
    CHECK(handleCommand("CALACC 3 0 0 0 1 1 1", cfg, r, sizeof r) == CmdAction::None);
    CHECK(handleCommand("RESETCAL 3", cfg, r, sizeof r) == CmdAction::None && !cfg.cal[3].accValid);
    CHECK(handleCommand("SAVE", cfg, r, sizeof r) == CmdAction::Save);
    CHECK(handleCommand("CALIBRATE", cfg, r, sizeof r) == CmdAction::Calibrate);
    CHECK(handleCommand("BOGUS", cfg, r, sizeof r) == CmdAction::Error);
    CHECK(handleCommand("   ", cfg, r, sizeof r) == CmdAction::None);
    return 0;
}

static int testFilterAndPacket() {
    Madgwick f(0.2f);
    const float ax = 0.f, ay = std::sin(0.5f) * kG, az = std::cos(0.5f) * kG;  // roll 0.5 rad
    for (int i = 0; i < 2000; ++i) f.update(0, 0, 0, ax, ay, az, 0.01f);
    CHECK(std::fabs(2 * std::atan2(f.q().x, f.q().w) - 0.5f) < 2e-3f);

    uint8_t buf[kMaxPacket];
    PacketWriter w(buf, sizeof buf);
    w.begin(kTypeQuat, 7, 1234, kFlagCalibrate);
    w.addQuat(3, kStatusOk, -1.f, 0.f, 0.f, 0.f);
    size_t n = w.finish();
    CHECK(n == kHeaderSize + kQuatRecSize);
    CHECK(buf[0] == 0x4E && buf[1] == 0x4B && buf[2] == 1 && buf[3] == 1 && buf[12] == 1 && buf[13] == kFlagCalibrate);
    CHECK(buf[16] == 3 && (int16_t)(buf[18] | buf[19] << 8) > 16000);  // sign flipped to +w
    const float v[3] = {1, 2, 3};
    w.begin(kTypeRaw9, 0, 0, 0);
    for (int i = 0; i < 8; ++i) w.addRaw9(i, 0, v, v, v);
    CHECK(w.finish() == kHeaderSize + 8 * kRaw9RecSize && kMaxPacket == kHeaderSize + 8 * kRaw9RecSize);
    uint8_t tiny[8];
    PacketWriter w2(tiny, sizeof tiny);
    w2.begin(kTypeQuat, 0, 0, 0);
    CHECK(w2.finish() == 0);  // overflow detected
    return 0;
}

static int selftest() {
    if (testDrivers() || testCommands() || testFilterAndPacket()) return 1;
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

static int runVqf(const char* path, bool useMag) {
    FILE* fp = std::fopen(path, "r");
    if (!fp) return 2;
    VQF f(0.01);
    double v[9];
    char line[512];
    while (std::fgets(line, sizeof line, fp)) {
        int k = std::sscanf(line, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &v[7], &v[8]);
        if (k < 6) continue;
        vqf_real_t g[3] = {vqf_real_t(v[0]), vqf_real_t(v[1]), vqf_real_t(v[2])};
        vqf_real_t a[3] = {vqf_real_t(v[3]), vqf_real_t(v[4]), vqf_real_t(v[5])};
        f.updateGyr(g);
        f.updateAcc(a);
        vqf_real_t q[4];
        if (useMag && k == 9) {
            vqf_real_t m[3] = {vqf_real_t(v[6]), vqf_real_t(v[7]), vqf_real_t(v[8])};
            f.updateMag(m);
            f.getQuat9D(q);
        } else {
            f.getQuat6D(q);
        }
        std::printf("%.9f,%.9f,%.9f,%.9f\n", double(q[0]), double(q[1]), double(q[2]), double(q[3]));
    }
    std::fclose(fp);
    return 0;
}

static void hex(const uint8_t* b, size_t n) { for (size_t i = 0; i < n; ++i) std::printf("%02x", b[i]); std::puts(""); }

static int packet() {
    uint8_t buf[kMaxPacket];
    PacketWriter w(buf, sizeof buf);
    w.begin(kTypeQuat, 42, 123456, kFlagCalibrate);
    w.addQuat(0, kStatusOk, 1, 0, 0, 0);
    w.addQuat(4, kStatusSaturated, 0.5f, -0.5f, 0.5f, -0.5f);
    hex(buf, w.finish());
    const float acc[3] = {0.1f, -9.81f, 0.25f}, gyr[3] = {1.5f, 0.f, -0.003f}, mag[3] = {0.2f, -0.4f, 0.1f};
    w.begin(kTypeRaw, 43, 7, 0);
    w.addRaw(5, kStatusOk, acc, gyr);
    hex(buf, w.finish());
    w.begin(kTypeRaw9, 44, 8, kFlagMag);
    w.addRaw9(2, kStatusOk, acc, gyr, mag);
    hex(buf, w.finish());
    return 0;
}

int main(int argc, char** argv) {
    if (argc >= 2 && !std::strcmp(argv[1], "selftest")) return selftest();
    if (argc >= 3 && !std::strcmp(argv[1], "madgwick")) return madgwick(argv[2]);
    if (argc >= 3 && !std::strcmp(argv[1], "vqf")) return runVqf(argv[2], argc >= 4);
    if (argc >= 2 && !std::strcmp(argv[1], "packet")) return packet();
    std::fprintf(stderr, "usage: test_host selftest | madgwick file.csv | vqf file.csv [mag] | packet\n");
    return 1;
}
