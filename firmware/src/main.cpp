// Kinesis suit firmware
// ESP32 reads up to 8 MPU6050s through a TCA9548A mux at 200 Hz, fuses each
// with a Madgwick filter and streams orientations (or raw data) over WiFi UDP
// at 100 Hz using the Kinesis v1 protocol.
//
// LED: fast blink = keep still (gyro bias calibration), solid = streaming,
//      slow blink = WiFi not connected, double blink = sensor missing.
// BOOT button: send the CALIBRATE flag (stand in a T-pose first).
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>

#include "config.h"
#include "imu_bus.h"
#include "kinesis_protocol.h"
#include "madgwick.h"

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
};

static WireBus bus;
static Tca9548a<WireBus> mux(bus);
static Mpu6050<WireBus> imu(bus);

struct Node {
    bool ok = false;
    float bias[3] = {0, 0, 0};
    Madgwick filter{cfg::kBeta};
    ImuSample last{};
    uint8_t status = kStatusMissing;
};
static Node nodes[cfg::kNodeCount];

static WiFiUDP udp;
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

static bool readNode(uint8_t i, ImuSample& s) {
    return mux.select(cfg::kChannel[i]) && imu.read(s, nodes[i].bias);
}

static void initSensors() {
    if (!mux.present()) Serial.println("!! TCA9548A not found at 0x70 - check SDA/SCL wiring");
    for (uint8_t i = 0; i < cfg::kNodeCount; ++i) {
        nodes[i].ok = mux.select(cfg::kChannel[i]) && imu.begin();
        nodes[i].status = nodes[i].ok ? kStatusOk : kStatusMissing;
        Serial.printf("node %u (mux ch %u): %s\n", i, cfg::kChannel[i], nodes[i].ok ? "MPU6050 ok" : "MISSING");
    }
}

// Average the gyros while the wearer stands still; retry if anyone moved.
static void calibrateGyroBias() {
    const float zero[3] = {0, 0, 0};
    for (int attempt = 0; attempt < 5; ++attempt) {
        Serial.println("Keep still: measuring gyro bias...");
        Stats3 st[cfg::kNodeCount];
        Stats3 acc[cfg::kNodeCount];
        const uint32_t period = 1000000UL / cfg::kSampleHz;
        uint32_t next = micros();
        for (uint16_t k = 0; k < cfg::kBiasSamples; ++k) {
            for (uint8_t i = 0; i < cfg::kNodeCount; ++i) {
                ImuSample s;
                if (nodes[i].ok && mux.select(cfg::kChannel[i]) && imu.read(s, zero)) {
                    st[i].add(s.gyr);
                    acc[i].add(s.acc);
                }
            }
            digitalWrite(cfg::kPinLed, (k / 10) & 1);
            next += period;
            while (static_cast<int32_t>(micros() - next) < 0) {}
        }
        bool still = true;
        for (uint8_t i = 0; i < cfg::kNodeCount; ++i)
            if (nodes[i].ok && st[i].maxStd() > cfg::kStillGyroStd) still = false;
        if (still || attempt == 4) {
            for (uint8_t i = 0; i < cfg::kNodeCount; ++i) {
                for (int a = 0; a < 3; ++a) nodes[i].bias[a] = static_cast<float>(st[i].mean[a]);
                nodes[i].filter.initFromAccel(acc[i].mean[0], acc[i].mean[1], acc[i].mean[2]);
            }
            Serial.println(still ? "Gyro bias calibrated." : "Gave up waiting for stillness; using last estimate.");
            return;
        }
        Serial.println("Movement detected - retrying.");
    }
}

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
    Serial.printf("IP %s -> streaming to %s:%u\n", WiFi.localIP().toString().c_str(),
                  target.toString().c_str(), cfg::kUdpPort);
}

void IRAM_ATTR onCalButton() { calPacketsLeft = 3; }  // flag 3 packets in case one is lost

void setup() {
    Serial.begin(115200);
    pinMode(cfg::kPinLed, OUTPUT);
    pinMode(cfg::kPinCalButton, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(cfg::kPinCalButton), onCalButton, FALLING);
    Wire.begin(cfg::kPinSda, cfg::kPinScl, cfg::kI2cHz);
    Serial.println("\n== Kinesis suit ==");
    initSensors();
    connectWifi();
    calibrateGyroBias();
    udp.begin(cfg::kUdpPort);
    digitalWrite(cfg::kPinLed, HIGH);
}

void loop() {
    static const uint32_t samplePeriod = 1000000UL / cfg::kSampleHz;
    static const uint32_t sendEvery = cfg::kSampleHz / cfg::kSendHz;
    static uint32_t next = micros();
    static uint32_t tick = 0;
    static uint32_t lastStat = 0, overruns = 0;

    // ---- sample + fuse every node ------------------------------------------------
    const float dt = 1.0f / cfg::kSampleHz;
    for (uint8_t i = 0; i < cfg::kNodeCount; ++i) {
        Node& n = nodes[i];
        if (!n.ok) continue;
        ImuSample s;
        if (!readNode(i, s)) { n.status = kStatusMissing; continue; }
        n.status = s.saturated ? kStatusSaturated : kStatusOk;
        n.last = s;
        n.filter.update(s.gyr[0], s.gyr[1], s.gyr[2], s.acc[0], s.acc[1], s.acc[2], dt);
    }

    // ---- send ---------------------------------------------------------------------
    if (++tick % sendEvery == 0 && (WiFi.getMode() == WIFI_AP || WiFi.status() == WL_CONNECTED)) {
        uint8_t flags = 0;
        if (calPacketsLeft) { flags |= kFlagCalibrate; --calPacketsLeft; }
        PacketWriter w(pkt, sizeof pkt);
        w.begin(cfg::kMode == cfg::Mode::Quat ? kTypeQuat : kTypeRaw, seq++, micros(), flags);
        for (uint8_t i = 0; i < cfg::kNodeCount; ++i) {
            const Node& n = nodes[i];
            if (cfg::kMode == cfg::Mode::Quat) {
                const Quat& q = n.filter.q();
                w.addQuat(i, n.status, q.w, q.x, q.y, q.z);
            } else {
                w.addRaw(i, n.status, n.last.acc, n.last.gyr);
            }
        }
        const size_t len = w.finish();
        udp.beginPacket(target, cfg::kUdpPort);
        udp.write(pkt, len);
        udp.endPacket();
    }

    // ---- status ---------------------------------------------------------------------
    if (millis() - lastStat > 5000) {
        lastStat = millis();
        uint8_t missing = 0;
        for (auto& n : nodes) missing += n.status == kStatusMissing;
        Serial.printf("seq %lu  overruns %lu  missing %u  rssi %d\n",
                      (unsigned long)seq, (unsigned long)overruns, missing, WiFi.RSSI());
        if (missing) blink(2, 60);
        if (WiFi.getMode() != WIFI_AP && WiFi.status() != WL_CONNECTED) WiFi.reconnect();
        digitalWrite(cfg::kPinLed, WiFi.getMode() == WIFI_AP || WiFi.status() == WL_CONNECTED);
    }

    // ---- fixed-rate scheduler -------------------------------------------------------
    next += samplePeriod;
    int32_t slack = static_cast<int32_t>(next - micros());
    if (slack > 0) delayMicroseconds(slack);
    else { ++overruns; next = micros(); }
}
