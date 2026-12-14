#pragma once
#include "normal_wire.h"
#include <cstddef>
#include <cstdint>

namespace fp2_wire {
// Transaction-specific writes/monitor reads are checked by their owning client.
inline bool normal_tx_allowed(uint8_t operation, const uint8_t *payload, size_t size,
                              bool targets_enabled, bool orientation_enabled,
                              bool posture_enabled = false) {
  return (operation == FP2_WIRE_QUERY && size == 2 &&
          payload[0] == fp2_attribute_high(FP2_ATTR_ROOM_PRESENCE) &&
          payload[1] == fp2_attribute_low(FP2_ATTR_ROOM_PRESENCE)) ||
         (operation == FP2_WIRE_ACK && size == 4 && payload[2] == 0 && payload[3] == 0) ||
         (targets_enabled && operation == FP2_WIRE_WRITE && size == 4 &&
          payload[0] == fp2_attribute_high(FP2_ATTR_TARGETS_ENABLED) &&
          payload[1] == fp2_attribute_low(FP2_ATTR_TARGETS_ENABLED) && payload[2] == 4 && payload[3] == 1) ||
         (posture_enabled && operation == FP2_WIRE_WRITE && size == 4 &&
          payload[0] == fp2_attribute_high(FP2_ATTR_POSTURE_REPORTING) &&
          payload[1] == fp2_attribute_low(FP2_ATTR_POSTURE_REPORTING) && payload[2] == 4 && payload[3] == 1) ||
         (orientation_enabled && (operation == FP2_WIRE_RESPONSE || operation == FP2_WIRE_REPORT) &&
          ((size == 5 && payload[0] == fp2_attribute_high(FP2_ATTR_INSTALLATION_ANGLE) &&
            payload[1] == fp2_attribute_low(FP2_ATTR_INSTALLATION_ANGLE) && payload[2] == 1) ||
           (size == 4 && payload[0] == fp2_attribute_high(FP2_ATTR_SENSOR_ORIENTATION) &&
            payload[1] == fp2_attribute_low(FP2_ATTR_SENSOR_ORIENTATION) && payload[2] == 0)));
}
}  // namespace fp2_wire
