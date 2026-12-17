#include "targets.h"
#include <algorithm>
#include <utility>

namespace fp2_wire {
namespace {
uint16_t be16(const uint8_t *p) {
  return static_cast<uint16_t>((uint16_t(p[0]) << 8) | p[1]);
}
int16_t signed_be16(const uint8_t *p) {
  const int32_t value = be16(p);
  return static_cast<int16_t>(value >= 32768 ? value - 65536 : value);
}
}  // namespace
const char *posture_name(uint8_t code) {
  switch (static_cast<Posture>(code)) {
    case Posture::SITTING: return "sitting";
    case Posture::STANDING: return "standing";
    case Posture::NONE: return "none";
  }
  return nullptr;
}

Posture posture_in_zone(const TargetSnapshot &snapshot, uint8_t zone) {
  Posture result = Posture::NONE;
  if (zone < 1 || zone > 30) return result;
  for (const auto &target : snapshot.targets) {
    if (target.status != 0 || target.zone != zone) continue;
    if (target.posture == static_cast<uint8_t>(Posture::STANDING)) return Posture::STANDING;
    if (target.posture == static_cast<uint8_t>(Posture::SITTING)) result = Posture::SITTING;
  }
  return result;
}

bool decode_targets(const Frame &frame, TargetSnapshot &output) {
  const auto &p = frame.payload;
  if (frame.operation != FP2_WIRE_REPORT || p.size() < 6 || p.size() > FP2_WIRE_MAX_PAYLOAD ||
      p[0] != 1 || p[1] != fp2_attribute_low(FP2_ATTR_TARGET_SNAPSHOT) || p[2] != 6) return false;
  const size_t declared = be16(p.data() + 3);
  const size_t count = p[5];
  if (declared != 1 + 14 * count || p.size() != 5 + declared) return false;
  TargetSnapshot result;
  result.sequence = frame.sequence;
  result.targets.reserve(count);
  for (size_t i = 0; i < count; ++i) {
    const auto *record = p.data() + 6 + 14 * i;
    Target target;
    target.slot = record[0];
    target.x_cm = signed_be16(record + 1);
    target.y_cm = signed_be16(record + 3);
    target.vx_cm_s = signed_be16(record + 5);
    target.vy_cm_s = signed_be16(record + 7);
    target.snr_raw = be16(record + 9);
    target.status = record[11];
    target.posture = record[12];
    target.zone = record[13];
    std::copy(record, record + 14, target.raw.begin());
    result.targets.push_back(target);
  }
  output = std::move(result);
  return true;
}
}  // namespace fp2_wire
