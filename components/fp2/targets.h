#pragma once
#include "protocol.h"
#include <array>

namespace fp2_wire {
// 0117 byte 12. FW1's classifier votes over its window; ties and new tracks
// resolve to STANDING, so without the 0157 posture enable every track reads
// STANDING. NONE (0xFF) accompanies a nonzero status byte.
enum class Posture : uint8_t { SITTING = 1, STANDING = 2, NONE = 0xFF };
// Stable lowercase name, or nullptr for a code FW1 is not known to send.
const char *posture_name(uint8_t code);

// Lossless 0117 record. Field meanings follow docs/protocol.md.
struct Target {
  uint8_t slot{};            // tracker slot 0..9; reused, not a person ID
  int16_t x_cm{};            // across the sensor face; +400 is grid column 0
  int16_t y_cm{};            // distance out from the sensor
  uint16_t z_raw{};          // always zero in FW1
  uint16_t speed_cm_s{};     // planar speed magnitude, not a signed velocity
  uint16_t snr_raw{};        // scaled tracker statistic; not dB
  uint8_t status{};          // 0 normal; nonzero feeds the native target filter
  uint8_t posture{};         // see Posture
  uint8_t zone{};            // first native zone at the position; 0 none
  std::array<uint8_t, 14> raw{};
};
struct TargetSnapshot {
  uint8_t sequence{};
  std::vector<Target> targets;
};
// Only exact 0117/op5/type6 snapshots within the transport 2048-byte payload
// bound. No invented target capacity or eligibility/posture filter. Empty is
// valid; malformed input leaves output unchanged. No clock, I/O or freshness.
bool decode_targets(const Frame &frame, TargetSnapshot &output);
// Posture of the normal-status tracks the radar itself places in this native
// zone (record byte 13): STANDING if any stands, else SITTING if any sits, else
// NONE. Where zones overlap the radar names only the lowest zone ID, so only
// that zone has a posture there.
Posture posture_in_zone(const TargetSnapshot &snapshot, uint8_t zone);
}  // namespace fp2_wire
