#pragma once
#include <cstddef>
#include <cstring>
// In-memory stand-in for the ESP32 NVS Preferences API.
struct Preferences {
    static inline unsigned char store[4096];
    static inline size_t storeLen = 0;
    bool begin(const char*, bool) { return true; }
    void end() {}
    size_t getBytes(const char*, void* buf, size_t len) {
        if (storeLen != len) return 0;
        std::memcpy(buf, store, len);
        return len;
    }
    size_t putBytes(const char*, const void* buf, size_t len) {
        std::memcpy(store, buf, len);
        storeLen = len;
        return len;
    }
};
