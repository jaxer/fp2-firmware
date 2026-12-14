#include "configuration_result.h"
#include <array>
#include <cassert>
#include <cstring>
#include <limits>

using fp2_wire::ConfigurationReader;
using fp2_wire::format_configuration_result;

int main() {
  ConfigurationReader::Result result{};
  result.zone_id = 30;
  result.active_byte = 255;
  result.sensitivity = 2;
  result.type = 3;
  result.close_away = 1;
  result.completed_at = 4294967295U;
  result.mask.fill(0xab);
  char text[512];
  const char *zone = "{\"kind\":\"zone\",\"id\":30,\"active_raw\":255,\"sensitivity\":2,\"type\":3,\"close_away_raw\":1,\"mask\":\""
      "abababababababababababababababababababababababababababababababababababababababab"
      "\",\"source\":\"radar_ram\",\"observed_ms\":4294967295}";
  assert(format_configuration_result(result, text, sizeof(text)));
  assert(std::strcmp(text, zone) == 0);
  // Includes the exact ESPHome sensor limit and the terminator boundary.
  const size_t length = std::strlen(text);
  assert(format_configuration_result(result, text, 255));
  assert(!format_configuration_result(result, text, length));
  assert(format_configuration_result(result, text, length + 1));
  assert(!format_configuration_result(result, text, 1));
  assert(text[0] == 0);
  assert(!format_configuration_result(result, nullptr, 0));

  result.kind = ConfigurationReader::Kind::SPECIAL_MAP;
  result.attribute = 265;
  result.completed_at = 0;
  result.mask.fill(0);
  assert(format_configuration_result(result, text, sizeof(text)));
  assert(std::strcmp(text, "{\"kind\":\"map\",\"attribute\":265,\"mask\":\""
      "00000000000000000000000000000000000000000000000000000000000000000000000000000000"
      "\",\"source\":\"radar_ram\",\"observed_ms\":0}") == 0);

  result.kind = ConfigurationReader::Kind::SCALAR;
  result.attribute = 262;
  result.raw_value = 4294967295U;
  result.wire_value = -4294967292LL;
  assert(format_configuration_result(result, text, sizeof(text)));
  assert(std::strcmp(text, "{\"kind\":\"scalar\",\"attribute\":262,\"raw\":4294967295,\"wire\":-4294967292,\"source\":\"radar_ram\",\"observed_ms\":0}") == 0);
  result.wire_value = std::numeric_limits<int64_t>::min();
  assert(format_configuration_result(result, text, sizeof(text)));
  assert(std::strstr(text, "\"wire\":-9223372036854775808,"));
  result.wire_value = std::numeric_limits<int64_t>::max();
  assert(format_configuration_result(result, text, sizeof(text)));
  assert(std::strstr(text, "\"wire\":9223372036854775807,"));
}
