#include "zone_forecast.h"
#include <cassert>
using namespace fp2_wire;

static void rectangle(ZoneForecast::Readback &map, int id, int left, int right, int top, int bottom) {
  auto *zone = map.data() + (id - 1) * FP2_READBACK_ZONE_BYTES;
  zone[0] = 1;
  for (int y = top; y < bottom; ++y)
    for (int x = left; x < right; ++x)
      zone[4 + y * 2 + x / 8] |= 0x80 >> (x % 8);
}

int main() {
  ZoneForecast predictor;
  ZoneForecast::Readback map{};
  rectangle(map, 1, 0, 16, 0, 4);
  rectangle(map, 2, 4, 10, 2, 12);
  rectangle(map, 30, 5, 7, 5, 7);
  Target walker{};
  walker.x_cm = 125;
  walker.y_cm = 25;
  walker.vy_cm_s = 50;
  TargetSnapshot frame{0, {walker}};
  uint32_t now = 0xffffff00;
  auto step = [&]() { now += 100; return predictor.update(frame, now); };
  assert(step().approaching == 0);
  predictor.configure(map);
  // 1.5 s before reaching the first shared cell, on the very first frame.
  assert(step().approaching == 2);
  assert(predictor.prelight(now) == 2);
  map[FP2_READBACK_STATES_OFFSET] = 2;
  predictor.configure(map);
  assert(predictor.prelight(now) == 2);  // Reading occupancy preserves the original deadline.
  auto &t = frame.targets[0];
  t.vy_cm_s = -50;
  assert(step().approaching == 0);
  assert(predictor.prelight(now + 1399) == 2);
  assert(predictor.prelight(now + 1400) == 0);  // including millis wrap
  now += 1500;
  // Already in the overlap: no late green outline. A turn can extend light.
  t.y_cm = 125;
  t.vy_cm_s = 100;
  assert(step().approaching == (1u << 29));
  assert(predictor.prelight(now) == (2u | (1u << 29)));
  t.status = 255;
  assert(step().approaching == 0);
  t.status = 0;
  t.y_cm = 225;
  t.vy_cm_s = 150;
  assert(step().approaching == (1u << 29));  // crosses chair before endpoint
  t.vy_cm_s = -175;
  assert(step().leaving == 0);
  now += 151;
  assert(step().leaving == 0);  // A 251 ms gap starts a new confirmation window.
  predictor.configure(map);  // An unchanged map preserves departure confirmation.
  auto reverse = step();
  assert(reverse.approaching == 1 && reverse.leaving == 2);
  walker.slot = 2;
  walker.y_cm = 225;
  walker.vy_cm_s = 0;
  frame.targets.push_back(walker);
  assert(step().leaving == 0);
  frame.targets.clear();
  assert(step().leaving == 0);
  walker.y_cm = 50;
  walker.vy_cm_s = 29;
  frame.targets.push_back(walker);
  assert(step().approaching == 0);
  frame.targets[0].vy_cm_s = 30;
  assert(step().approaching == 2);
  frame.targets[0].x_cm = 220;  // 20 cm to the side of the projected line
  assert(step().approaching == 2);
  rectangle(map, 3, 10, 12, 0, 4);
  predictor.configure(map);
  assert(predictor.prelight(now) == 0);
  assert(step().approaching == 2);
  predictor.invalidate();
  assert(step().approaching == 0 && predictor.prelight(now) == 0);
}
