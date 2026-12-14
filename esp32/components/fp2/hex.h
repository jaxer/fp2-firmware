#pragma once
#include <cstddef>
#include <cstdint>

namespace fp2_wire {
inline int hex_nibble(char value) {
  if (value >= '0' && value <= '9') return value - '0';
  if (value >= 'a' && value <= 'f') return value - 'a' + 10;
  if (value >= 'A' && value <= 'F') return value - 'A' + 10;
  return -1;
}
// Caller owns space for exactly 2*size bytes; no terminator is appended.
inline void encode_hex(const uint8_t *input, size_t size, char *output) {
  static constexpr char DIGITS[] = "0123456789abcdef";
  for (size_t i = 0; i < size; ++i) {
    output[2*i] = DIGITS[input[i] >> 4];
    output[2*i+1] = DIGITS[input[i] & 15];
  }
}
}  // namespace fp2_wire
