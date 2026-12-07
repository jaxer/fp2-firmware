#include "report_names.h"
#include "targets.h"
#include <cstdio>

namespace fp2_wire {
namespace {
const char *motion_name(uint32_t code) {
  switch (code) {
    case 0: return "targets appeared";
    case 1: return "all targets gone";
    case 6: return "receding";
    case 7: return "approaching";
    default: return nullptr;
  }
}
const char *zone_event_name(uint32_t code) {
  switch (code) {
    case 0x01: return "enter";
    case 0x02: return "leave";
    case 0x04: return "occupied";
    case 0x08: return "vacant";
    case 0x10: return "approach";
    case 0x20: return "away";
    default: return nullptr;
  }
}
}  // namespace

bool describe_report(uint16_t attribute, uint32_t value, char *out, size_t size) {
  if (out == nullptr || size == 0) return false;
  const char *name = nullptr;
  uint32_t key = 0;
  const char *key_label = nullptr;
  if (attribute == 0x0103) {
    name = motion_name(value);
  } else if (attribute == 0x0115 && value <= 0xffff) {
    key = value >> 8;
    key_label = "zone";
    name = key >= 1 && key <= 30 ? zone_event_name(value & 0xff) : nullptr;
  } else if (attribute == 0x0154 && value <= 0xffff) {
    key = value >> 8;
    key_label = "slot";
    const uint8_t code = value & 0xff;
    name = key <= 9 && code != uint8_t(Posture::NONE) ? posture_name(code) : nullptr;
  }
  if (name == nullptr) return false;
  if (key_label == nullptr) std::snprintf(out, size, "%s", name);
  else std::snprintf(out, size, "%s %u %s", key_label, unsigned(key), name);
  return true;
}
}  // namespace fp2_wire
