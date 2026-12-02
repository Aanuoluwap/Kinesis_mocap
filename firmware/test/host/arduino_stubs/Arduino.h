// Minimal Arduino-ESP32 API surface so main.cpp can be compile-checked on a PC (CI).
// Not a simulator: functions do nothing useful.
#pragma once
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#define IRAM_ATTR
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define FALLING 2
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline int digitalPinToInterrupt(int p) { return p; }
inline void attachInterrupt(int, void (*)(), int) {}
inline uint32_t micros() { static uint32_t t = 0; return t += 5000; }
inline uint32_t millis() { return micros() / 1000; }
inline void delay(uint32_t) {}
inline void delayMicroseconds(uint32_t) {}
struct String { const char* s = ""; const char* c_str() const { return s; } };
struct HardwareSerial {
    void begin(unsigned long) {}
    void println(const char* s = "") { std::puts(s); }
    void print(char) {}
    int available() { return 0; }
    int read() { return -1; }
    int printf(const char* f, ...) { va_list a; va_start(a, f); int n = std::vprintf(f, a); va_end(a); return n; }
};
inline HardwareSerial Serial;
