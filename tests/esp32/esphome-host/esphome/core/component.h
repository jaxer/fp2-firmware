#pragma once
#include <cstdint>
namespace esphome {
class Component { public: virtual ~Component()=default; virtual void setup() {} virtual void loop() {} virtual void dump_config() {} };
inline uint32_t encode_uint32(uint8_t a,uint8_t b,uint8_t c,uint8_t d) { return uint32_t(a)<<24|uint32_t(b)<<16|uint32_t(c)<<8|d; }
}
