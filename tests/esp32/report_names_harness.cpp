#include "report_names.h"
#include <cassert>
#include <cstring>
using namespace fp2_wire;
static bool is(uint16_t id, uint32_t v, const char *want) {
  char b[48]; return describe_report(id, v, b, sizeof b) && std::strcmp(b, want) == 0;
}
int main() {
  assert(is(0x0103, 0, "targets appeared") && is(0x0103, 1, "all targets gone"));
  assert(is(0x0103, 6, "receding") && is(0x0103, 7, "approaching"));
  assert(is(0x0115, 0x0201, "zone 2 enter") && is(0x0115, 0x0202, "zone 2 leave"));
  assert(is(0x0115, 0x1e04, "zone 30 occupied") && is(0x0115, 0x0108, "zone 1 vacant"));
  assert(is(0x0115, 0x0310, "zone 3 approach") && is(0x0115, 0x0320, "zone 3 away"));
  assert(is(0x0154, 0x0301, "slot 3 sitting") && is(0x0154, 0x0002, "slot 0 standing"));
  char b[8] = "keep";
  assert(!describe_report(0x0103, 3, b, sizeof b));
  assert(!describe_report(0x0115, 0x0003, b, sizeof b));   // zone 0
  assert(!describe_report(0x0115, 0x1f01, b, sizeof b));   // zone 31
  assert(!describe_report(0x0115, 0x0240, b, sizeof b));   // unknown event
  assert(!describe_report(0x0154, 0x0aff, b, sizeof b));   // slot 10
  assert(!describe_report(0x0154, 0x0103, b, sizeof b));   // unknown posture
  assert(!describe_report(0x0104, 1, b, sizeof b));
  assert(std::strcmp(b, "keep") == 0);
  char tiny[6]; assert(describe_report(0x0115, 0x0201, tiny, sizeof tiny) && std::strlen(tiny) == 5);
  return 0;
}
