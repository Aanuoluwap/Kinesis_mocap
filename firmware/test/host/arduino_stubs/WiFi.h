#pragma once
#include <Arduino.h>
enum wifi_mode_t { WIFI_OFF, WIFI_STA, WIFI_AP };
enum wl_status_t { WL_IDLE_STATUS, WL_CONNECTED };
struct IPAddress {
    IPAddress() {}
    IPAddress(uint8_t, uint8_t, uint8_t, uint8_t) {}
    bool fromString(const char*) { return true; }
    String toString() const { return {}; }
};
struct WiFiClass {
    void mode(wifi_mode_t m) { m_ = m; }
    wifi_mode_t getMode() { return m_; }
    bool softAP(const char*, const char*) { return true; }
    IPAddress softAPIP() { return {}; }
    IPAddress localIP() { return {}; }
    void setSleep(bool) {}
    void begin(const char*, const char*) {}
    wl_status_t status() { return WL_CONNECTED; }
    void reconnect() {}
    int RSSI() { return -50; }
    wifi_mode_t m_ = WIFI_OFF;
};
inline WiFiClass WiFi;
