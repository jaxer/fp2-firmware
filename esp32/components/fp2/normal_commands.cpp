#include "normal_commands.h"
#include "hex.h"
#include <utility>

namespace fp2_commands {
namespace {
bool valid_map(uint32_t sequence, const uint8_t *map, size_t length) {
  return sequence <= 255 && map != nullptr && length == 40;
}
fp2_wire::Frame start(uint32_t sequence, uint32_t id, uint8_t tag) {
  return {static_cast<uint8_t>(sequence), FP2_WIRE_WRITE,
          {static_cast<uint8_t>(id >> 8), static_cast<uint8_t>(id), tag}};
}
}  // namespace

bool decode_mask_hex(const std::string &hex, std::vector<uint8_t> &output) {
  if (hex.size() != 80) return false;
  std::vector<uint8_t> decoded;
  decoded.reserve(40);
  for (size_t i = 0; i < hex.size(); i += 2) {
    const int high = fp2_wire::hex_nibble(hex[i]), low = fp2_wire::hex_nibble(hex[i + 1]);
    if (high < 0 || low < 0) return false;
    decoded.push_back(static_cast<uint8_t>((high << 4) | low));
  }
  output = std::move(decoded);
  return true;
}

bool zone_geometry(uint32_t sequence, uint32_t zone, const uint8_t *map,
                   size_t length, fp2_wire::Frame &output) {
  if (zone < 1 || zone > 30 || !valid_map(sequence, map, length)) return false;
  auto result = start(sequence, FP2_ATTR_ZONE_MASK, FP2_VALUE_OCTETS);
  result.payload.insert(result.payload.end(), {0, 41, static_cast<uint8_t>(zone)});
  result.payload.insert(result.payload.end(), map, map + length);
  output = std::move(result);
  return true;
}

bool special_map(uint32_t sequence, uint32_t id, const uint8_t *map,
                 size_t length, fp2_wire::Frame &output) {
  if ((id != FP2_ATTR_ROOM_MASK && id != FP2_ATTR_TIMEOUT_MASK && id != FP2_ATTR_INTERFERENCE_MASK) ||
      !valid_map(sequence, map, length)) return false;
  auto result = start(sequence, id, FP2_VALUE_OCTETS);
  result.payload.insert(result.payload.end(), {0, 40});
  result.payload.insert(result.payload.end(), map, map + length);
  output = std::move(result);
  return true;
}

bool scalar_control(uint32_t sequence, uint32_t id, uint32_t value,
                    fp2_wire::Frame &output) {
  uint32_t maximum;
  switch (id) {
    case FP2_ATTR_PRIVACY_EXPANSION: case FP2_ATTR_INSTALLATION_ORIENTATION: maximum = 2; break;
    case FP2_ATTR_DETECTION_SENSITIVITY: case FP2_ATTR_ROOM_PLACEMENT: maximum = 3; break;
    default: return false;
  }
  if (sequence > 255 || value > maximum) return false;
  auto result = start(sequence, id, FP2_VALUE_BYTE);
  result.payload.push_back(static_cast<uint8_t>(value));
  output = std::move(result);
  return true;
}

bool sleep_desk_setting(uint32_t sequence, uint32_t id, fp2_wire::Frame &output) {
  if (sequence > 255) return false;
  auto result = start(sequence, id, FP2_VALUE_BYTE);
  switch (id) {
    case FP2_ATTR_INSTALLATION_ANGLE: result.payload.insert(result.payload.end(), {0, 90}); result.payload[2] = FP2_VALUE_WORD; break;
    case FP2_ATTR_SLEEP_ZONE_SIZE: result.payload.insert(result.payload.end(), {0, 200, 0, 200}); result.payload[2] = FP2_VALUE_DWORD; break;
    case FP2_ATTR_TARGETS_ENABLED: result.payload.push_back(1); result.payload[2] = FP2_VALUE_BOOLEAN; break;
    case FP2_ATTR_SENSOR_ORIENTATION: case FP2_ATTR_INSTALLATION_ORIENTATION:
    case FP2_ATTR_SLEEP_ZONE_MOUNT: case FP2_ATTR_ROOM_PLACEMENT: result.payload.push_back(0); break;
    default: return false;
  }
  output = std::move(result);
  return true;
}

bool zone_property(uint32_t sequence, uint32_t id, uint32_t zone,
                   uint32_t value, fp2_wire::Frame &output) {
  if (sequence > 255 || zone < 1 || zone > 30) return false;
  switch (id) {
    case FP2_ATTR_ZONE_SENSITIVITY: if (value < 1 || value > 3) return false; break;
    case FP2_ATTR_ZONE_TYPE: if (value > 39) return false; break;
    case FP2_ATTR_ZONE_CLOSE_AWAY_ENABLED: if (value > 1) return false; break;
    default: return false;
  }
  auto result = start(sequence, id, FP2_VALUE_WORD);
  result.payload.insert(result.payload.end(),
                        {static_cast<uint8_t>(zone), static_cast<uint8_t>(value)});
  output = std::move(result);
  return true;
}
}  // namespace fp2_commands
