#include "protocol.h"
#include "wire_frame.h"

namespace fp2_wire {
bool Parser::feed(uint8_t byte, Frame &frame) {
  if (buffer_.size() == FP2_WIRE_MAX_FRAME) {
    buffer_.erase(buffer_.begin());
    ++rejected_;
  }
  buffer_.push_back(byte);
  const auto scan = fp2_wire_scan(buffer_.data(), buffer_.size());
  rejected_ += scan.rejected;
  if (scan.length != 0) {
    const auto start = scan.offset;
    frame.sequence = buffer_[start + 3];
    frame.operation = buffer_[start + 4];
    frame.payload.assign(buffer_.begin() + start + FP2_WIRE_HEADER_SIZE,
                         buffer_.begin() + start + scan.length - 2);
    ++good_;
  }
  buffer_.erase(buffer_.begin(), buffer_.begin() + scan.offset + scan.length);
  return scan.length != 0;
}

bool decode_scalar(const Frame &frame, uint16_t &id, uint8_t &type, uint32_t &value) {
  const auto &p = frame.payload;
  if (frame.operation == FP2_WIRE_QUERY || p.size() < 4) return false;
  const uint8_t tag = p[2];
  size_t bytes;
  switch (tag) {
    case 0: case 4: bytes = 1; break;
    case 1: bytes = 2; break;
    case 2: bytes = 4; break;
    default: return false;
  }
  if (p.size() != bytes + 3) return false;
  uint32_t scalar = 0;
  for (size_t i = 3; i < p.size(); ++i) scalar = (scalar << 8) | p[i];
  if (tag == 4) scalar = scalar != 0;
  id = (uint16_t(p[0]) << 8) | p[1];
  type = tag;
  value = scalar;
  return true;
}
}  // namespace fp2_wire
