#include "configuration_result.h"
#include "hex.h"
#include <cstdio>

namespace fp2_wire {
bool format_configuration_result(const ConfigurationReader::Result &result,
                                 char *text, size_t capacity) {
  char mask[81];
  ::fp2_wire::encode_hex(result.mask.data(), result.mask.size(), mask);
  mask[80] = 0;
  int length;
  if (result.kind == ::fp2_wire::ConfigurationReader::Kind::ZONE) {
    length = std::snprintf(text, capacity,
        "{\"kind\":\"zone\",\"id\":%u,\"active_raw\":%u,\"sensitivity\":%u,\"type\":%u,\"close_away_raw\":%u,\"mask\":\"%s\",\"source\":\"radar_ram\",\"observed_ms\":%lu}",
        unsigned(result.zone_id), unsigned(result.active_byte), unsigned(result.sensitivity),
        unsigned(result.type), unsigned(result.close_away), mask, static_cast<unsigned long>(result.completed_at));
  } else if (result.kind == ::fp2_wire::ConfigurationReader::Kind::SPECIAL_MAP) {
    length = std::snprintf(text, capacity,
        "{\"kind\":\"map\",\"attribute\":%u,\"mask\":\"%s\",\"source\":\"radar_ram\",\"observed_ms\":%lu}", unsigned(result.attribute), mask, static_cast<unsigned long>(result.completed_at));
  } else {
    length = std::snprintf(text, capacity,
        "{\"kind\":\"scalar\",\"attribute\":%u,\"raw\":%lu,\"wire\":%lld,\"source\":\"radar_ram\",\"observed_ms\":%lu}",
        unsigned(result.attribute), static_cast<unsigned long>(result.raw_value), static_cast<long long>(result.wire_value), static_cast<unsigned long>(result.completed_at));
  }
  return length > 0 && size_t(length) < capacity;
}
}  // namespace fp2_wire
