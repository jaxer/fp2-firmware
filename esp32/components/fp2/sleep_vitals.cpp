#include "sleep_vitals.h"
#include <algorithm>

namespace fp2_wire {
void SleepVitals::clear() {
  have_packet_ = packet_stale_ = state_stale_ = false;
  presence_known_ = bed_known_ = coarse_known_ = false;
  ++revision_;
}
void SleepVitals::enable(bool enabled) {
  if (enabled_ != enabled) { enabled_ = enabled; clear(); }
}
void SleepVitals::scene(uint8_t scene) {
  if (scene_ != scene) { scene_ = scene; clear(); }
}
void SleepVitals::generation(uint32_t generation) {
  if (generation_ != generation) { generation_ = generation; clear(); }
}
bool SleepVitals::fresh(uint32_t now) const {
  return enabled_ && have_packet_ && (scene_ < 0 || scene_ == SLEEP_SCENE) &&
         uint32_t(now - packet_.received_ms) <= STALE_MS;
}
bool SleepVitals::state_fresh(uint32_t now) const {
  return enabled_ && (scene_ < 0 || scene_ == SLEEP_SCENE) &&
         (have_packet_ || presence_known_ || bed_known_ || coarse_known_) &&
         uint32_t(now - last_state_ms_) <= STALE_MS;
}
bool SleepVitals::ingest(const Frame &frame, uint32_t now) {
  if (!enabled_ || frame.operation != FP2_WIRE_REPORT) return false;
  const auto &p = frame.payload;
  if (p.size() < 2) return false;
  const uint16_t attribute = (uint16_t(p[0]) << 8) | p[1];
  if (attribute == FP2_ATTR_SLEEP_VITALS) {
    if (p.size() != 17 || p[2] != FP2_VALUE_OCTETS || p[3] != 0 || p[4] != 12) return false;
    std::copy(p.begin() + 5, p.end(), packet_.bytes.begin());
    packet_.sequence = frame.sequence;
    packet_.received_ms = now;
    have_packet_ = true;
    packet_stale_ = false;
  } else {
    if (p.size() != 4 || p[2] != FP2_VALUE_BYTE) return false;
    switch (attribute) {
      case FP2_ATTR_SLEEP_PRESENCE:
        if (p[3] > 1) return false;
        presence_known_ = true; presence_ = p[3] != 0; break;
      case FP2_ATTR_BED_IN_OUT:
        if (p[3] > 1) return false;
        bed_known_ = true; in_bed_ = p[3] == 0; break;
      case FP2_ATTR_SLEEP_STATE:
        if (p[3] > 2) return false;
        coarse_known_ = true; coarse_state_ = p[3]; break;
      case FP2_ATTR_SLEEP_EVENT:
        if (p[3] < 1 || p[3] > 2) return false;
        break;
      default: return false;
    }
  }
  last_state_ms_ = now;
  state_stale_ = false;
  ++revision_;
  return true;
}
bool SleepVitals::expire(uint32_t now) {
  bool changed = false;
  if (have_packet_ && !packet_stale_ && uint32_t(now - packet_.received_ms) > STALE_MS) {
    packet_stale_ = true; changed = true;
  }
  if ((have_packet_ || presence_known_ || bed_known_ || coarse_known_) && !state_stale_ &&
      uint32_t(now - last_state_ms_) > STALE_MS) {
    state_stale_ = true; changed = true;
  }
  if (changed) ++revision_;
  return changed;
}
SleepVitals::Validity SleepVitals::validity(bool heart, uint32_t now) const {
  if (!enabled_ || !have_packet_ || (scene_ >= 0 && scene_ != SLEEP_SCENE)) return Validity::UNKNOWN;
  if (!fresh(now)) return Validity::STALE;
  const auto &r = packet_.bytes;
  if (r[11] == 0 || (presence_known_ && !presence_) || (bed_known_ && !in_bed_) ||
      (coarse_known_ && coarse_state_ == 0)) return Validity::ABSENT;
  // Initial 70/15 and cached nonzero rates can be carried at confidence0.
  // Confidence50 is intentional abstention, never a lower-confidence lock.
  if (r[11] < 2 || r[11] > 5 || r[heart ? 5 : 8] != 100 || r[heart ? 3 : 6] == 0)
    return Validity::WITHHELD;
  return Validity::REPORTED;
}
const char *SleepVitals::label(Validity value) {
  switch (value) {
    case Validity::UNKNOWN: return "unknown";
    case Validity::STALE: return "stale";
    case Validity::ABSENT: return "absent";
    case Validity::WITHHELD: return "withheld";
    case Validity::REPORTED: return "reported";
  }
  return "unknown";
}
}  // namespace fp2_wire
