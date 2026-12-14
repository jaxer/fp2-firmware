#pragma once
#include "configuration_reader.h"
#include "native_snapshot.h"
#include "protocol.h"
#include "radar_readback_wire.h"
#include "radar_retire_wire.h"
#include <array>

namespace fp2_wire {
// Whole-configuration read-back from radar release 1001 and later: one QUERY,
// one RESPONSE carrying every zone, scalar, mask and the zone occupancy.
class RadarReadback {
 public:
  static constexpr uint32_t TIMEOUT_MS = 2000;
  // False while a request is in flight; a finished read can be restarted.
  bool start(uint32_t now);
  // The request frame, once per start.
  bool next_request(uint32_t now, uint8_t sequence, Frame &out);
  // True when the frame was a read-back response for this request.
  bool ingest(const Frame &frame, uint32_t now);
  // Fails a request that has had no answer for TIMEOUT_MS; true once failed.
  bool expired(uint32_t now);
  bool busy() const { return phase_ == Phase::REQUEST || phase_ == Phase::WAIT; }
  bool complete() const { return phase_ == Phase::DONE; }
  bool failed() const { return phase_ == Phase::ERROR; }
  uint32_t completed_at() const { return completed_at_; }
  const std::array<uint8_t, FP2_READBACK_DATA_SIZE> &data() const { return data_; }
  // One item in the shape of a monitor read; false for an attribute not carried.
  bool result(uint32_t attribute, uint32_t zone, ConfigurationReader::Result &out) const;
  void zone_states(NativeSnapshot &out) const;

 private:
  enum class Phase { IDLE, REQUEST, WAIT, DONE, ERROR };
  Phase phase_{Phase::IDLE};
  uint32_t started_at_{}, sent_at_{}, completed_at_{};
  std::array<uint8_t, FP2_READBACK_DATA_SIZE> data_{};
};
bool is_readback_response(const Frame &frame);
}  // namespace fp2_wire
