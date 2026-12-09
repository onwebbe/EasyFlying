#pragma once
#include <cstddef>
#include <cstdint>
#include <cmath>

inline void delay(unsigned long) {}
inline void delayMicroseconds(unsigned int) {}

constexpr uint8_t OUTPUT = 1;
constexpr uint8_t LOW = 0;
inline uint16_t testPinDuty[16] = {};
inline void pinMode(uint8_t, uint8_t) {}
inline void digitalWrite(uint8_t pin, uint8_t value) { testPinDuty[pin] = value; }
inline void analogWrite(uint8_t pin, uint16_t duty) { testPinDuty[pin] = duty; }
inline void analogWriteRange(uint16_t) {}
inline void analogWriteFreq(uint16_t) {}
inline uint32_t testNowUs = 0;
inline uint32_t micros() { return testNowUs; }
inline uint32_t millis() { return testNowUs / 1000; }
