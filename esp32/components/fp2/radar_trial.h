#pragma once

#include <cstdint>
#include "radar_release_wire.h"

namespace fp2_wire {

class RadarTrial {
 public:
  enum class State { IDLE, PREFLIGHT, STARTING, WATCHING, CONFIRMING, CHECKING_ROLLBACK,
                     CONFIRMED, ROLLED_BACK, PREFLIGHT_FAILED, UNVERIFIED, RESET_FAILED };
  enum class Action { NONE, SEND, RESET };

  bool start(uint32_t generation, uint32_t previous, uint32_t challenge, uint32_t now,
             bool loader_held = false);
  Action advance(uint32_t now, bool can_send, Fp2ReleaseMessage &request);
  void observe(const Fp2ReleaseMessage &response, uint32_t now);
  void reset_failed() { this->state_ = State::RESET_FAILED; }
  bool active() const;
  State state() const { return this->state_; }

 private:
  void begin_boot(State state, uint32_t now);
  State state_{State::IDLE};
  uint32_t generation_{0};
  uint32_t previous_{0};
  uint32_t challenge_{0};
  uint32_t started_at_{0};
  uint32_t last_sent_at_{0};
  uint32_t first_frames_{0};
};

}  // namespace fp2_wire
