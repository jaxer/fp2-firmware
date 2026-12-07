#pragma once
#include <cstddef>
#include <cstdint>

namespace fp2_wire {
// Human label for a scalar radar report whose codes are decoded in
// docs/protocol.md (0103 motion, 0115 zone events, 0154 posture by slot).
// Writes a NUL-terminated label and returns true; returns false and leaves
// the buffer untouched for any other attribute or an undecoded code.
bool describe_report(uint16_t attribute, uint32_t value, char *out, size_t size);
}  // namespace fp2_wire
