#include "radar_readback.h"
#include <algorithm>

namespace fp2_wire {
namespace {
constexpr uint16_t SCALARS[] = FP2_READBACK_SCALAR_ATTRIBUTES;
constexpr uint16_t MAPS[] = FP2_READBACK_MAP_ATTRIBUTES;
uint32_t be32(const uint8_t *p) { return uint32_t(p[0]) << 24 | uint32_t(p[1]) << 16 | uint32_t(p[2]) << 8 | p[3]; }
}  // namespace

bool is_readback_response(const Frame &frame) {
  return frame.operation == FP2_WIRE_RESPONSE && fp2_readback_attribute(frame.payload.data(), frame.payload.size());
}

bool RadarReadback::start(uint32_t now) {
  if (busy()) return false;
  phase_ = Phase::REQUEST;
  started_at_ = now;
  return true;
}

bool RadarReadback::next_request(uint32_t now, uint8_t sequence, Frame &out) {
  if (phase_ != Phase::REQUEST) return false;
  out.sequence = sequence;
  out.operation = FP2_WIRE_QUERY;
  out.payload.assign(FP2_READBACK_REQUEST_SIZE, 0);
  fp2_readback_request(out.payload.data());
  phase_ = Phase::WAIT;
  sent_at_ = now;
  return true;
}

bool RadarReadback::ingest(const Frame &frame, uint32_t now) {
  if (phase_ != Phase::WAIT || !is_readback_response(frame)) return false;
  uint8_t status = FP2_READBACK_UNSUPPORTED;
  const uint8_t *data = fp2_readback_match(frame.payload.data(), frame.payload.size(), &status);
  if (data == nullptr) {
    phase_ = Phase::ERROR;
    return true;
  }
  std::copy(data, data + FP2_READBACK_DATA_SIZE, data_.begin());
  completed_at_ = now;
  phase_ = Phase::DONE;
  return true;
}

bool RadarReadback::expired(uint32_t now) {
  if (phase_ == Phase::WAIT && uint32_t(now - sent_at_) >= TIMEOUT_MS) phase_ = Phase::ERROR;
  return phase_ == Phase::ERROR;
}

bool RadarReadback::result(uint32_t attribute, uint32_t zone, ConfigurationReader::Result &out) const {
  if (phase_ != Phase::DONE) return false;
  out = ConfigurationReader::Result{};
  out.attribute = static_cast<uint16_t>(attribute);
  out.started_at = started_at_;
  out.completed_at = completed_at_;
  out.requests = 1;
  if (attribute == FP2_ATTR_ZONE_MASK) {
    if (zone < 1 || zone > FP2_READBACK_ZONES) return false;
    const uint8_t *z = data_.data() + FP2_READBACK_ZONES_OFFSET + (zone - 1) * FP2_READBACK_ZONE_BYTES;
    out.kind = ConfigurationReader::Kind::ZONE;
    out.zone_id = static_cast<uint8_t>(zone);
    out.active_byte = z[0];
    out.sensitivity = z[1];
    out.type = z[2];
    out.close_away = z[3];
    std::copy(z + 4, z + 4 + FP2_READBACK_MASK_BYTES, out.mask.begin());
    return true;
  }
  if (zone != 0) return false;
  for (size_t i = 0; i < FP2_READBACK_SCALAR_COUNT; ++i) {
    if (SCALARS[i] != attribute) continue;
    out.kind = ConfigurationReader::Kind::SCALAR;
    out.raw_value = be32(data_.data() + FP2_READBACK_SCALARS_OFFSET + 4 * i);
    out.wire_value = attribute == FP2_ATTR_PRIVACY_EXPANSION ? int64_t(3) - out.raw_value : out.raw_value;
    return true;
  }
  for (size_t i = 0; i < FP2_READBACK_MAP_COUNT; ++i) {
    if (MAPS[i] != attribute) continue;
    out.kind = ConfigurationReader::Kind::SPECIAL_MAP;
    const uint8_t *mask = data_.data() + FP2_READBACK_MAPS_OFFSET + FP2_READBACK_MASK_BYTES * i;
    std::copy(mask, mask + FP2_READBACK_MASK_BYTES, out.mask.begin());
    return true;
  }
  return false;
}

void RadarReadback::zone_states(NativeSnapshot &out) const {
  out = NativeSnapshot{};
  out.started_at = started_at_;
  out.completed_at = completed_at_;
  out.requests = 1;
  for (size_t i = 0; i < FP2_READBACK_ZONES; ++i) {
    const uint8_t state = data_[FP2_READBACK_STATES_OFFSET + i];
    auto &zone = out.zones[i];
    zone.configured = state != 0;
    zone.known = state != 0;
    zone.occupied = state == 2;
    zone.active_byte = data_[FP2_READBACK_ZONES_OFFSET + i * FP2_READBACK_ZONE_BYTES];
  }
}
}  // namespace fp2_wire
