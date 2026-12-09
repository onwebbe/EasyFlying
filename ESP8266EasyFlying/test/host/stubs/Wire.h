#pragma once
#include <cstdint>

// No QMI8658 on this test bus; the driver must fall back to MPU6050.
struct TestWire {
    void beginTransmission(uint8_t) {}
    void write(uint8_t) {}
    int endTransmission(bool = true) { return 1; }
    void requestFrom(uint8_t, uint8_t) {}
    int available() { return 0; }
    int read() { return 0; }
};
inline TestWire Wire;
