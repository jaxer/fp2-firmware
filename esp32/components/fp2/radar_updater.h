#pragma once

#include <cstddef>
#include <cstdint>
#include "radar_firmware.h"
#include "radar_install_wire.h"
#include "radar_trial.h"

namespace fp2_wire {

// One radar firmware install, driven by the caller: advance() says what to do next, the on_*()
// calls report what happened. No I/O, no clock, no allocation; fp2_radar_update.cpp is the glue.
//
// Sequence: STATUS probe of the running application (learns its release generation; a factory
// application does not answer) -> recovery probe (resets the radar into the loader) ->
// BEGIN/BLOCK*/SEAL for the next free release generation -> the existing release trial.
// Any failure after the first BEGIN sends ABORT; every failure then resets the radar.
class RadarUpdater {
 public:
  enum class State { IDLE, PROBING, RECOVERY, CHECKSUM, BEGIN, BLOCKS, SEAL, TRIAL, ABORTING, RESETTING,
                     UP_TO_DATE, INSTALLED, ROLLED_BACK, FAILED };
  enum class Action { NONE, SEND_STATUS, OPEN_RECOVERY, SEND_INSTALL, START_TRIAL, RESET };
  struct Step {
    Fp2ReleaseMessage status{};     // SEND_STATUS
    uint32_t ticket{0};             // OPEN_RECOVERY
    Fp2InstallMessage install{};    // SEND_INSTALL
    const uint8_t *block{nullptr};  // 512 bytes belonging to install, only for BLOCK
    uint32_t generation{0};         // START_TRIAL
    uint32_t previous{0};
  };

  static constexpr uint32_t STATUS_TRIES = 3, STATUS_INTERVAL_MS = 1000;
  static constexpr uint32_t REPLY_TIMEOUT_MS = 15000, MESSAGE_TRIES = 3, ABORT_TIMEOUT_MS = 5000;
  static constexpr uint32_t GENERATION_PROBES = 16;

  // installed_version: last software version the radar reported, 0 if unknown.
  bool start(const RadarFirmware &firmware, uint32_t installed_version, uint32_t seed, uint32_t now);
  Action advance(uint32_t now, bool can_send, Step &step);

  void on_status(const Fp2ReleaseMessage &reply);
  void on_recovery(bool loader_answered);
  void on_install_reply(const Fp2InstallMessage &reply, bool accepted);
  void on_trial(RadarTrial::State state);
  // The caller could not carry out the last OPEN_RECOVERY or START_TRIAL.
  void refused();

  State state() const { return this->state_; }
  bool active() const { return this->state_ >= State::PROBING && this->state_ <= State::RESETTING; }
  bool waiting_for_recovery() const { return this->state_ == State::RECOVERY && this->requested_; }
  bool trial_running() const { return this->state_ == State::TRIAL && this->requested_; }
  uint32_t percent() const;
  // "idle", "probing", "recovery", "preparing", "uploading N%", "sealing", "trial", "up_to_date",
  // "installed", "rolled_back", "failed:<reason>"
  const char *text() const;
  uint32_t generation() const { return this->candidate_; }
  uint32_t running_generation() const { return this->running_; }

 private:
  uint32_t random_();
  void fail_(const char *reason, bool reset = true);
  void send_(Step &step, uint8_t command, uint32_t value, uint32_t now);
  bool timed_out_(uint32_t now, uint32_t limit) const { return now - this->sent_at_ >= limit; }

  const RadarFirmware *firmware_{nullptr};
  State state_{State::IDLE};
  const char *reason_{""};
  mutable char text_[40]{};
  uint32_t rng_{1};
  uint32_t running_{0};
  uint32_t floor_{0};  // highest generation the loader accepted from this object; survives runs
  uint32_t candidate_{0};
  uint32_t probes_{0};
  uint32_t challenge_{0};
  uint32_t ticket_{0};
  uint32_t crc_{0};
  uint32_t position_{0};
  uint32_t sent_at_{0};
  uint32_t attempts_{0};
  uint8_t outstanding_{0};  // install command awaiting a reply, 0 if none
  bool requested_{false};
  bool begun_{false};
  bool reset_after_{true};
  uint8_t block_[RadarFirmware::BLOCK_BYTES]{};
};

}  // namespace fp2_wire
