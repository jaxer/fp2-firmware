#pragma once
#include "targets.h"
#include "radar_readback_wire.h"

namespace fp2_wire {
// Bit 0 is zone 1. Native occupancy remains independent of predictions.
struct Forecast {
  uint32_t approaching{}, leaving{};
};

class ZoneForecast {
 public:
  using Readback = std::array<uint8_t, FP2_READBACK_DATA_SIZE>;
  void configure(const Readback &data);
  void invalidate() { ready_ = false; pending_ = 0; clear_tracks(); }
  void clear_tracks() { previous_exits_.fill(0); }
  bool ready() const { return ready_; }
  uint32_t prelight(uint32_t now);
  Forecast update(const TargetSnapshot &snapshot, uint32_t now);

 private:
  struct Projection {
    uint32_t path{};       // Any zone crossed in the approach window.
    uint32_t destinations{};  // Direct path at 0.8 s or 1 s.
  };
  Projection project(const Target &target, uint32_t here) const;

  // Partial intersections are transit space. A nested zone still belongs
  // to its parent, so arriving at a chair can also mean entering the room.
  uint32_t membership(int x, int y) const;
  uint32_t destinations(uint32_t cell) const;
  std::array<uint32_t, FP2_READBACK_MASK_BYTES * 8> cells_{};
  std::array<uint32_t, FP2_READBACK_ZONES> overlaps_{};
  std::array<uint32_t, FP2_READBACK_ZONES> predicted_at_{};
  uint32_t pending_{};
  std::array<uint32_t, 10> previous_exits_{};
  uint32_t last_ms_{};
  bool ready_{};
};
}  // namespace fp2_wire
