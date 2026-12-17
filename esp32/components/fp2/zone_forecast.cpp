#include "zone_forecast.h"
#include <cmath>

namespace fp2_wire {
namespace {
constexpr int MIN_SPEED_CM_S = 30;
constexpr int SAMPLE_MS = 100;
constexpr int LOOKAHEAD_STEPS = 2000 / SAMPLE_MS;
constexpr float MAX_HALF_WIDTH_CM = 30.0f;
constexpr uint32_t EXIT_CONFIRM_MS = 250;
constexpr uint32_t PRELIGHT_HOLD_MS = 1500;
static_assert(FP2_READBACK_ZONES <= 32, "Zone membership must fit in a uint32_t");
}  // namespace

void ZoneForecast::configure(const Readback &data) {
  // Reads also refresh occupancy. Only a change to the geometry cancels a forecast.
  bool changed = !ready_;
  for (size_t i = 0; i < cells_.size(); ++i) {
    uint32_t zones = 0;
    for (size_t z = 0; z < overlaps_.size(); ++z) {
      const auto *zone = data.data() + FP2_READBACK_ZONES_OFFSET + z * FP2_READBACK_ZONE_BYTES;
      if (zone[0] && (zone[4 + i / 8] & (0x80u >> (i % 8)))) zones |= 1u << z;
    }
    changed |= cells_[i] != zones;
    cells_[i] = zones;
  }
  if (!changed) return;
  invalidate();

  // Two zones partially overlap if they share a cell and each has a cell of its own.
  for (size_t z = 0; z < overlaps_.size(); ++z) {
    uint32_t shared = 0, outside = 0, parents = ~0u;
    for (const auto cell : cells_) {
      if (cell & (1u << z)) {
        shared |= cell;
        parents &= cell;
      } else {
        outside |= cell;
      }
    }
    overlaps_[z] = shared & outside & ~parents;
  }
  ready_ = true;
}

uint32_t ZoneForecast::membership(int x, int y) const {
  const int across = 400 - x;
  if (across < 0 || across >= 800 || y < 0 || y >= 1000) return 0;
  return cells_[(y / 50) * 16 + across / 50];
}

uint32_t ZoneForecast::destinations(uint32_t cell) const {
  uint32_t result = cell;
  for (size_t z = 0; z < overlaps_.size(); ++z)
    if (cell & overlaps_[z]) result &= ~(1u << z);
  return result;
}

uint32_t ZoneForecast::prelight(uint32_t now) {
  for (size_t z = 0; z < predicted_at_.size() && pending_; ++z) {
    if (now - predicted_at_[z] >= PRELIGHT_HOLD_MS) pending_ &= ~(1u << z);
  }
  return pending_;
}

ZoneForecast::Projection ZoneForecast::project(const Target &t, uint32_t here) const {
  const int vx = t.vx_cm_s, vy = t.vy_cm_s;
  const float speed = std::hypot(float(vx), float(vy));
  if (speed < MIN_SPEED_CM_S) return {0, here};

  Projection result{};
  for (int step = 1; step <= LOOKAHEAD_STEPS; ++step) {
    const int elapsed_ms = step * SAMPLE_MS;
    const int x = t.x_cm + vx * elapsed_ms / 1000;
    const int y = t.y_cm + vy * elapsed_ms / 1000;
    const uint32_t center = membership(x, y);
    // Allow a slight turn for arrivals. Require a direct path for departures.
    const float width = MAX_HALF_WIDTH_CM * step / LOOKAHEAD_STEPS;
    const int dx = int(-vy * width / speed), dy = int(vx * width / speed);
    result.path |= center | membership(x + dx, y + dy) | membership(x - dx, y - dy);
    if (elapsed_ms == 800 || elapsed_ms == 1000) result.destinations |= destinations(center);
  }
  return result;
}

Forecast ZoneForecast::update(const TargetSnapshot &snapshot, uint32_t now) {
  Forecast result{};
  if (!ready_) return result;
  if (now - last_ms_ > EXIT_CONFIRM_MS) clear_tracks();
  last_ms_ = now;
  decltype(previous_exits_) next{};
  uint32_t staying = 0, requests = 0;
  for (const auto &t : snapshot.targets) {
    if (t.slot >= next.size() || t.status != 0) continue;
    const uint32_t source = membership(t.x_cm, t.y_cm);
    const uint32_t here = destinations(source);
    const auto projection = project(t, here);
    result.approaching |= projection.path & ~source;

    // In a shared cell a turn toward the exclusive part can request light
    // even though the track has already entered the zone.
    requests |= source & ~here & projection.destinations;
    next[t.slot] = here & ~projection.destinations;
    const uint32_t leaving = next[t.slot] & previous_exits_[t.slot];
    result.leaving |= leaving;
    staying |= here & ~leaving;
  }
  previous_exits_ = next;
  requests |= result.approaching;
  pending_ |= requests;
  for (size_t z = 0; z < predicted_at_.size(); ++z)
    if (requests & (1u << z)) predicted_at_[z] = now;
  result.leaving &= ~(staying | result.approaching);
  return result;
}
}  // namespace fp2_wire
