// Kinesis suit firmware v0.4
// ESP32 reads up to 8 IMUs through a TCA9548A mux (each auto-detected:
// ICM-45686, ICM-42688-P or MPU-6050, plus an optional QMC6309/QMC5883L
// magnetometer on the same channel), fuses each with VQF and streams
// orientations (or raw data) over WiFi UDP at 100 Hz, Kinesis protocol v1.
//
// LED: fast blink = keep still (gyro bias), solid = streaming,
//      slow blink = WiFi not connected, double blink = sensor missing.
// BOOT button: send the CALIBRATE flag (stand in a T-pose first).
// Commands: UDP port 5006 or Serial, see include/commands.h.
#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>

#include "commands.h"
#include "config.h"
#include "imu_bus.h"
#include "kinesis_protocol.h"
#include "madgwick.h"
#include "vqf.hpp"

using namespace kinesis;

// ---- Arduino Wire adapter for the templated drivers ---------------------------
struct WireBus {
    bool write(uint8_t addr, const uint8_t* d, size_t n) {
        Wire.beginTransmission(addr);
        Wire.write(d, n);
        return Wire.endTransmission() == 0;
    }
    bool read(uint8_t addr, uint8_t reg, uint8_t* out, size_t n) {
        Wire.beginTransmission(addr);
        Wire.write(reg);
        if (Wire.endTransmission(false) != 0) return false;
        if (Wire.requestFrom(addr, static_cast<uint8_t>(n)) != n) return false;
        for (size_t i = 0; i < n; ++i) out[i] = Wire.read();
        return true;
    }
    void delayMs(uint32_t ms) { delay(ms); }
};

static WireBus bus;
static Tca9548a<WireBus> mux(bus);
static Imu<WireBus> imu(bus);
static Mag<WireBus> mag(bus);

struct Node {
    ImuType type = ImuType::None;
    uint8_t addr = 0x68;
    MagType magType = MagType::None;
    float bias[3] = {0, 0, 0};       // boot-time gyro bias (VQF refines it online)
    VQF* vqf = nullptr;
    Madgwick madgwick{cfg::kBeta};
    float lastAcc[3] = {0, 0, kG}, lastGyr[3] = {0, 0, 0}, lastMag[3] = {0, 0, 0};
    bool haveMag = false;
    uint8_t status = kStatusMissing;
    bool ok() const { return type != ImuType::None; }
};
static Node nodes[cfg::kNodeCount];

static DeviceConfig dev;
static Preferences prefs;
static WiFiUDP udp, cmdUdp;
static IPAddress target;
static uint8_t pkt[kMaxPacket];
static uint32_t seq = 0;
static volatile uint8_t calPacketsLeft = 0;

static void blink(int times, int ms) {
    for (int i = 0; i < times; ++i) {
        digitalWrite(cfg::kPinLed, HIGH); delay(ms);
        digitalWrite(cfg::kPinLed, LOW); delay(ms);
    }
}

// ---- persistence ------------------------------------------------------------------
static void loadConfig() {
    prefs.begin("kinesis", true);
    DeviceConfig tmp;
    size_t n = prefs.getBytes("cfg", &tmp, sizeof tmp);
    prefs.end();
    if (n == sizeof tmp && tmp.magic == kCfgMagic) dev = tmp;
}

static void saveConfig() {
    prefs.begin("kinesis", false);
    prefs.putBytes("cfg", &dev, sizeof dev);
    prefs.end();
}

// ---- sensors -----------------------------------------------------------------------
static void initSensors() {
    if (!mux.present()) Serial.println("!! TCA9548A not found at 0x70 - check SDA/SCL wiring");
    for (uint8_t i = 0; i < cfg::kNodeCount; ++i) {
        Node& n = nodes[i];
        if (!mux.select(cfg::kChannel[i])) continue;
        n.type = imu.detect(n.addr);
        if (n.ok() && !imu.begin(n.type, n.addr)) n.type = ImuType::None;
        n.magType = mag.detect();
        if (n.magType != MagType::None && !mag.begin(n.magType)) n.magType = MagType::None;
        n.status = n.ok() ? kStatusOk : kStatusMissing;
        Serial.printf("node %u (mux ch %u): %s @0x%02X, mag %s\n", i, cfg::kChannel[i],
                      imuName(n.type), n.addr, magName(n.magType));
    }
}

static float polledDt() { return 1.0f / cfg::kSampleHz; }

// Average the gyros while the wearer stands still; retry if anyone moved.
static void calibrateGyroBias() {
    for (int attempt = 0; attempt < 5; ++attempt) {
        Serial.println("Keep still: measuring gyro bias...");
        Stats3 st[cfg::kNodeCount];
        Stats3 acc[cfg::kNodeCount];
        const uint32_t period = 1000000UL / cfg::kSampleHz;
        uint32_t next = micros();
        for (uint16_t k = 0; k < cfg::kBiasSamples; ++k) {
            for (uint8_t i = 0; i < cfg::kNodeCount; ++i) {
                Node& n = nodes[i];
                if (!n.ok() || !mux.select(cfg::kChannel[i])) continue;
                imu.readAll(n.type, n.addr, [&](ImuSample& s) {
                    dev.cal[i].applyAcc(s.acc);
                    st[i].add(s.gyr);
                    acc[i].add(s.acc);
                });
            }
            digitalWrite(cfg::kPinLed, (k / 10) & 1);
            next += period;
            while (static_cast<int32_t>(micros() - next) < 0) {}
        }
        bool still = true;
        for (uint8_t i = 0; i < cfg::kNodeCount; ++i)
            if (nodes[i].ok() && st[i].maxStd() > cfg::kStillGyroStd) still = false;
        if (still || attempt == 4) {
            for (uint8_t i = 0; i < cfg::kNodeCount; ++i) {
                Node& n = nodes[i];
                for (int a = 0; a < 3; ++a) n.bias[a] = static_cast<float>(st[i].mean[a]);
                const float a0[3] = {float(acc[i].mean[0]), float(acc[i].mean[1]), float(acc[i].mean[2])};
                n.madgwick.initFromAccel(a0[0], a0[1], a0[2]);
                if (n.ok()) {
                    const float ts = n.type == ImuType::Icm45686 ? 1.f / 204.8f
                                   : n.type == ImuType::Icm42688 ? 1.f / 200.f : polledDt();
                    delete n.vqf;
                    n.vqf = new VQF(ts, ts, polledDt());
                }
            }
            Serial.println(still ? "Gyro bias calibrated." : "Gave up waiting for stillness; using last estimate.");
            return;
        }
        Serial.println("Movement detected - retrying.");
    }
}

static void sampleNode(uint8_t i) {
    Node& n = nodes[i];
    if (!n.ok()) return;
    if (!mux.select(cfg::kChannel[i])) { n.status = kStatusMissing; return; }
    const NodeCal& cal = dev.cal[i];
    const int got = imu.readAll(n.type, n.addr, [&](ImuSample& s) {
        cal.applyAcc(s.acc);
        for (int k = 0; k < 3; ++k) s.gyr[k] -= n.bias[k];
        const float dt = s.dt > 0 ? s.dt : polledDt();
        if (n.vqf && cfg::kFilter == cfg::Filter::Vqf) {
            vqf_real_t g[3] = {s.gyr[0], s.gyr[1], s.gyr[2]}, a[3] = {s.acc[0], s.acc[1], s.acc[2]};
            n.vqf->updateGyr(g);
            n.vqf->updateAcc(a);
        } else {
            n.madgwick.update(s.gyr[0], s.gyr[1], s.gyr[2], s.acc[0], s.acc[1], s.acc[2], dt);
        }
        for (int k = 0; k < 3; ++k) { n.lastAcc[k] = s.acc[k]; n.lastGyr[k] = s.gyr[k]; }
        n.status = s.saturated ? kStatusSaturated : kStatusOk;
    });
    if (got < 0) { n.status = kStatusMissing; return; }
    if (n.magType != MagType::None && mag.read(n.magType, n.lastMag)) {
        cal.applyMag(n.lastMag);
        n.haveMag = true;
        if (n.vqf && cfg::kUseMag && cal.magValid) {
            vqf_real_t m[3] = {n.lastMag[0], n.lastMag[1], n.lastMag[2]};
            n.vqf->updateMag(m);
        }
    }
}

static void nodeQuat(const Node& n, const NodeCal& cal, float q[4], bool& magRef) {
    magRef = false;
    if (n.vqf && cfg::kFilter == cfg::Filter::Vqf) {
        vqf_real_t out[4];
        if (cfg::kUseMag && n.haveMag && cal.magValid) { n.vqf->getQuat9D(out); magRef = true; }
        else n.vqf->getQuat6D(out);
        for (int k = 0; k < 4; ++k) q[k] = static_cast<float>(out[k]);
    } else {
        const Quat& m = n.madgwick.q();
        q[0] = m.w; q[1] = m.x; q[2] = m.y; q[3] = m.z;
    }
}

// ---- network ---------------------------------------------------------------------------
static void connectWifi() {
    if (strlen(KINESIS_WIFI_SSID) == 0) {
        WiFi.mode(WIFI_AP);
        WiFi.softAP("Kinesis-Suit", KINESIS_AP_PASS);
        target = IPAddress(192, 168, 4, 255);  // broadcast on the suit's own network
        Serial.printf("Hotspot 'Kinesis-Suit' up, IP %s\n", WiFi.softAPIP().toString().c_str());
        return;
    }
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);  // power save adds 100+ ms latency spikes
    WiFi.begin(KINESIS_WIFI_SSID, KINESIS_WIFI_PASS);
    Serial.printf("Connecting to %s", KINESIS_WIFI_SSID);
    for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; ++i) { blink(1, 125); Serial.print('.'); }
    Serial.println(WiFi.status() == WL_CONNECTED ? " ok" : " FAILED (will keep retrying)");
    target.fromString(KINESIS_TARGET_IP);
    Serial.printf("IP %s -> streaming to %s:%u, commands on %u\n", WiFi.localIP().toString().c_str(),
                  target.toString().c_str(), cfg::kUdpPort, cfg::kCmdPort);
}

static bool netUp() { return WiFi.getMode() == WIFI_AP || WiFi.status() == WL_CONNECTED; }

static void infoLines(void (*emit)(const char*, void*), void* ctx) {
    char line[160];
    for (uint8_t i = 0; i < cfg::kNodeCount; ++i) {
        const Node& n = nodes[i];
        snprintf(line, sizeof line, "NODE %u imu=%s mag=%s acccal=%d magcal=%d", i, imuName(n.type),
                 magName(n.magType), dev.cal[i].accValid, dev.cal[i].magValid);
        emit(line, ctx);
    }
    snprintf(line, sizeof line, "MODE %d FILTER %s", static_cast<int>(dev.mode),
             cfg::kFilter == cfg::Filter::Vqf ? "VQF" : "Madgwick");
    emit(line, ctx);
}

static void runCommand(const char* text, void (*emit)(const char*, void*), void* ctx) {
    char reply[96];
    switch (handleCommand(text, dev, reply, sizeof reply)) {
        case CmdAction::Info: infoLines(emit, ctx); break;
        case CmdAction::Save: saveConfig(); break;
        case CmdAction::Calibrate: calPacketsLeft = 3; break;
        default: break;
    }
    if (reply[0]) emit(reply, ctx);
}

static void emitSerial(const char* s, void*) { Serial.println(s); }
static void emitUdp(const char* s, void*) {
    cmdUdp.beginPacket(cmdUdp.remoteIP(), cmdUdp.remotePort());
    cmdUdp.write(reinterpret_cast<const uint8_t*>(s), strlen(s));
    cmdUdp.write(reinterpret_cast<const uint8_t*>("\n"), 1);
    cmdUdp.endPacket();
}

static void pollCommands() {
    static char serialLine[256];
    static size_t serialLen = 0;
    while (Serial.available()) {
        int c = Serial.read();
        if (c == '\n' || serialLen == sizeof serialLine - 1) {
            serialLine[serialLen] = 0;
            runCommand(serialLine, emitSerial, nullptr);
            serialLen = 0;
        } else if (c >= 0) {
            serialLine[serialLen++] = static_cast<char>(c);
        }
    }
    int size = cmdUdp.parsePacket();
    if (size > 0) {
        char buf[256];
        int len = cmdUdp.read(reinterpret_cast<uint8_t*>(buf), sizeof buf - 1);
        if (len > 0) {
            buf[len] = 0;
            runCommand(buf, emitUdp, nullptr);
        }
    }
}

static void sendPacket() {
    uint8_t flags = 0;
    if (calPacketsLeft) { flags |= kFlagCalibrate; --calPacketsLeft; }
    const uint8_t type = dev.mode == OutMode::Quat ? kTypeQuat : dev.mode == OutMode::Raw ? kTypeRaw : kTypeRaw9;
    float q[cfg::kNodeCount][4];
    if (type == kTypeQuat) {
        for (uint8_t i = 0; i < cfg::kNodeCount; ++i) {
            bool magRef = false;
            nodeQuat(nodes[i], dev.cal[i], q[i], magRef);
            if (magRef) flags |= kFlagMag;   // at least one node is magnetically referenced
        }
    }
    PacketWriter w(pkt, sizeof pkt);
    w.begin(type, seq++, micros(), flags);
    for (uint8_t i = 0; i < cfg::kNodeCount; ++i) {
        const Node& n = nodes[i];
        if (type == kTypeQuat) {
            w.addQuat(i, n.status, q[i][0], q[i][1], q[i][2], q[i][3]);
        } else if (type == kTypeRaw) {
            w.addRaw(i, n.status, n.lastAcc, n.lastGyr);
        } else {
            w.addRaw9(i, n.status, n.lastAcc, n.lastGyr, n.lastMag);
        }
    }
    const size_t len = w.finish();
    udp.beginPacket(target, cfg::kUdpPort);
    udp.write(pkt, len);
    udp.endPacket();
}

void IRAM_ATTR onCalButton() { calPacketsLeft = 3; }  // flag 3 packets in case one is lost

void setup() {
    Serial.begin(115200);
    pinMode(cfg::kPinLed, OUTPUT);
    pinMode(cfg::kPinCalButton, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(cfg::kPinCalButton), onCalButton, FALLING);
    Wire.begin(cfg::kPinSda, cfg::kPinScl, cfg::kI2cHz);
    Serial.println("\n== Kinesis suit v0.4 ==");
    loadConfig();
    initSensors();
    connectWifi();
    calibrateGyroBias();
    udp.begin(cfg::kUdpPort);
    cmdUdp.begin(cfg::kCmdPort);
    digitalWrite(cfg::kPinLed, HIGH);
}

void loop() {
    static const uint32_t samplePeriod = 1000000UL / cfg::kSampleHz;
    static const uint32_t sendEvery = cfg::kSampleHz / cfg::kSendHz;
    static uint32_t next = micros();
    static uint32_t tick = 0;
    static uint32_t lastStat = 0, overruns = 0;

    for (uint8_t i = 0; i < cfg::kNodeCount; ++i) sampleNode(i);
    if (++tick % sendEvery == 0 && netUp()) sendPacket();
    pollCommands();

    if (millis() - lastStat > 5000) {
        lastStat = millis();
        uint8_t missing = 0;
        for (auto& n : nodes) missing += n.status == kStatusMissing;
        Serial.printf("seq %lu  overruns %lu  missing %u  rssi %d\n",
                      (unsigned long)seq, (unsigned long)overruns, missing, WiFi.RSSI());
        if (missing) blink(2, 60);
        if (WiFi.getMode() != WIFI_AP && WiFi.status() != WL_CONNECTED) WiFi.reconnect();
        digitalWrite(cfg::kPinLed, netUp());
    }

    next += samplePeriod;
    int32_t slack = static_cast<int32_t>(next - micros());
    if (slack > 0) delayMicroseconds(slack);
    else { ++overruns; next = micros(); }
}
