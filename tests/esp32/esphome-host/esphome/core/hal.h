#pragma once
#include <cstdint>
namespace esphome {
inline uint32_t test_clock=0;
inline uint32_t millis() { return test_clock; }
inline void delay(uint32_t ms) { test_clock+=ms; }
inline void delayMicroseconds(uint32_t) {}
}
