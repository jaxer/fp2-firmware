#pragma once
#include "protocol.h"
#include <array>
#include <cstdint>

namespace fp2_wire {
// 0x0159 is a reported packet, not an estimation clock or a physiological lock.
class SleepVitals {
 public:
  static constexpr uint32_t STALE_MS = 20000;  // Three nominal 6.37 s reports.
  static constexpr uint8_t SLEEP_SCENE = 9;  // host_link.h; checked by host tests.
  enum class Validity { UNKNOWN, STALE, ABSENT, WITHHELD, REPORTED };
  struct Packet {
    std::array<uint8_t, 12> bytes{};
    uint8_t sequence{};
    uint32_t received_ms{};
  };
  void enable(bool enabled);
  void reset() { generation_ = 0; clear(); }
  void scene(uint8_t scene);
  void generation(uint32_t generation);
  bool ingest(const Frame &frame, uint32_t now);
  bool expire(uint32_t now);
  Validity validity(bool heart, uint32_t now) const;
  static const char *label(Validity value);
  bool enabled() const { return enabled_; }
  bool has_packet() const { return have_packet_; }
  bool fresh(uint32_t now) const;
  uint32_t revision() const { return revision_; }
  uint32_t generation() const { return generation_; }  // 0 means unavailable.
  int scene() const { return scene_; }  // -1 means no scene readback.
  const Packet &packet() const { return packet_; }
  bool presence_known() const { return presence_known_; }
  bool presence() const { return presence_; }
  bool bed_known() const { return bed_known_; }
  bool in_bed() const { return in_bed_; }
  bool coarse_known() const { return coarse_known_; }
  uint8_t coarse_state() const { return coarse_state_; }
  bool state_fresh(uint32_t now) const;
 private:
  void clear();
  bool enabled_{false}, have_packet_{false}, packet_stale_{false}, state_stale_{false};
  bool presence_known_{false}, presence_{false}, bed_known_{false}, in_bed_{false};
  bool coarse_known_{false};
  uint8_t coarse_state_{};
  int scene_{-1};
  uint32_t generation_{}, revision_{}, last_state_ms_{};
  Packet packet_{};
};
}  // namespace fp2_wire
