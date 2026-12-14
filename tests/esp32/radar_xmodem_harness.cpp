#include "radar_xmodem.h"

#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {
using fp2_wire::RadarXmodem;
using State = RadarXmodem::State;

struct Link {
  std::vector<uint8_t> wire;
  unsigned writes{0};
  bool readable{true};
};

bool read(void *context, size_t offset, uint8_t *out, size_t size) {
  if (!static_cast<Link *>(context)->readable) return false;
  assert(offset == 0 && size == 1);
  *out = 0x42;
  return true;
}

bool write(void *context, const uint8_t *bytes, size_t size) {
  auto &link = *static_cast<Link *>(context);
  ++link.writes;
  link.wire.assign(bytes, bytes + size);
  return true;
}
}  // namespace

int main() {
  RadarXmodem sender;
  Link link;
  auto tick = [&](uint32_t now) { sender.poll(now, &link, read, write); };
  sender.start(0, 1);
  sender.receive('B');
  tick(0);
  assert(sender.state() == State::FAILED && link.writes == 0);

  sender.start(0, 1);
  sender.receive(0xff);
  sender.receive('C');
  tick(1);
  assert(sender.state() == State::ACK && link.writes == 1);
  assert(link.wire.size() == 1029 && link.wire[0] == 2 && link.wire[1] == 1 &&
         link.wire[2] == 254 && link.wire[3] == 0x42 && link.wire[1026] == 0xff);
  const auto first = link.wire;
  tick(3001);
  assert(sender.state() == State::ACK && link.writes == 2 && link.wire == first);
  sender.receive(6);
  sender.receive(6);  // An extra buffered ACK cannot acknowledge the EOT.
  tick(3002);
  assert(sender.state() == State::EOT_ACK && link.wire == std::vector<uint8_t>{4});
  sender.receive(6);
  assert(sender.state() == State::COMPLETE && sender.blocks_acked() == 1);

  link.readable = false;
  sender.start(0, 1);
  sender.receive('C');
  tick(1);
  assert(sender.state() == State::FAILED && link.writes == 3);
  std::puts("radar XMODEM checks passed");
}
