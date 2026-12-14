#include "radar_updater.h"

#include <cstdio>
#include <cstring>

namespace fp2_wire {

uint32_t RadarUpdater::random_() {
  uint32_t x = this->rng_;
  x ^= x << 13;
  x ^= x >> 17;
  x ^= x << 5;
  this->rng_ = x ? x : 1;
  return this->rng_;
}

bool RadarUpdater::start(const RadarFirmware &firmware, uint32_t installed_version, uint32_t seed, uint32_t now) {
  if (this->active() || !firmware.valid()) return false;
  this->firmware_ = &firmware;
  this->rng_ = seed ? seed : 0x2545F491u;
  this->reason_ = "";
  this->running_ = 0;
  this->candidate_ = 0;
  this->probes_ = 0;
  this->attempts_ = 0;
  this->outstanding_ = 0;
  this->requested_ = false;
  this->begun_ = false;
  this->reset_after_ = true;
  this->sent_at_ = now;
  if (installed_version == firmware.version()) {
    this->state_ = State::UP_TO_DATE;
    return true;
  }
  // Always ask: a factory application simply does not answer, and an older build of ours
  // (version below 1000) still reports its release generation.
  (void) installed_version;
  this->state_ = State::PROBING;
  return true;
}

void RadarUpdater::fail_(const char *reason, bool reset) {
  if (!this->active()) return;
  this->reason_ = reason;
  this->reset_after_ = reset;
  this->requested_ = false;
  this->outstanding_ = 0;
  this->attempts_ = 0;
  this->state_ = this->begun_ ? State::ABORTING : (reset ? State::RESETTING : State::FAILED);
}

void RadarUpdater::send_(Step &step, uint8_t command, uint32_t value, uint32_t now) {
  this->ticket_ = this->random_();
  this->sent_at_ = now;
  this->outstanding_ = command;
  ++this->attempts_;
  step.install = {command, this->candidate_, value, this->ticket_};
}

RadarUpdater::Action RadarUpdater::advance(uint32_t now, bool can_send, Step &step) {
  step = Step{};
  switch (this->state_) {
    case State::PROBING:
      if (this->attempts_ >= STATUS_TRIES) {
        if (!this->timed_out_(now, STATUS_INTERVAL_MS)) return Action::NONE;
        this->state_ = State::RECOVERY;  // no answer: factory application, or none at all
        return Action::NONE;
      }
      if (!can_send || (this->attempts_ != 0 && !this->timed_out_(now, STATUS_INTERVAL_MS))) return Action::NONE;
      this->challenge_ = this->random_();
      this->sent_at_ = now;
      ++this->attempts_;
      step.status = {FP2_RELEASE_STATUS, this->challenge_, 0, 0};
      return Action::SEND_STATUS;

    case State::RECOVERY:
      if (this->requested_) return Action::NONE;
      this->requested_ = true;
      do {
        step.ticket = this->random_() & 0x7FFFFFFF;
      } while (step.ticket == 0 || step.ticket == 1000001);
      return Action::OPEN_RECOVERY;

    case State::CHECKSUM: {
      // The manifest carries the generation, so the CRC is per candidate. About 32 KB per call.
      const uint32_t bank = this->firmware_->bank_size();
      uint8_t chunk[RadarFirmware::BLOCK_BYTES];
      for (int i = 0; i < 64 && this->position_ < bank; ++i) {
        this->firmware_->read(this->candidate_, this->position_, chunk, sizeof(chunk));
        this->crc_ = crc32_update(this->crc_, chunk, sizeof(chunk));
        this->position_ += sizeof(chunk);
      }
      if (this->position_ >= bank) {
        this->state_ = State::BEGIN;
        this->attempts_ = 0;
        this->outstanding_ = 0;
      }
      return Action::NONE;
    }

    case State::BEGIN:
    case State::BLOCKS:
    case State::SEAL:
    case State::ABORTING: {
      const bool abort = this->state_ == State::ABORTING;
      if (this->outstanding_ != 0) {
        if (!this->timed_out_(now, abort ? ABORT_TIMEOUT_MS : REPLY_TIMEOUT_MS)) return Action::NONE;
        this->outstanding_ = 0;
        if (abort) {
          this->state_ = State::RESETTING;
          return Action::NONE;
        }
        if (this->attempts_ >= MESSAGE_TRIES) {
          this->fail_("timeout");
          return Action::NONE;
        }
      }
      if (!can_send) return Action::NONE;
      if (abort) {
        this->send_(step, FP2_INSTALL_ABORT, 0, now);
      } else if (this->state_ == State::BEGIN) {
        this->send_(step, FP2_INSTALL_BEGIN, this->crc_, now);
        // From here the loader may hold an install even if its reply is lost.
        this->begun_ = true;
      } else if (this->state_ == State::SEAL) {
        this->send_(step, FP2_INSTALL_SEAL, 0, now);
      } else {
        if (this->position_ >= this->firmware_->bank_size()) {
          this->state_ = State::SEAL;
          this->attempts_ = 0;
          return Action::NONE;
        }
        this->firmware_->read(this->candidate_, this->position_, this->block_, sizeof(this->block_));
        this->send_(step, FP2_INSTALL_BLOCK, this->position_, now);
        step.block = this->block_;
      }
      return Action::SEND_INSTALL;
    }

    case State::TRIAL:
      if (this->requested_) return Action::NONE;
      this->requested_ = true;
      step.generation = this->candidate_;
      step.previous = this->running_;
      return Action::START_TRIAL;

    case State::RESETTING:
      this->state_ = State::FAILED;
      return this->reset_after_ ? Action::RESET : Action::NONE;

    default:
      return Action::NONE;
  }
}

void RadarUpdater::on_status(const Fp2ReleaseMessage &reply) {
  if (this->state_ != State::PROBING || reply.command != FP2_RELEASE_STATUS || reply.challenge != this->challenge_ ||
      reply.generation == 0 || reply.generation > FP2_RELEASE_MAX_GENERATION)
    return;
  this->running_ = reply.generation;
  this->state_ = State::RECOVERY;
}

void RadarUpdater::on_recovery(bool loader_answered) {
  if (!this->waiting_for_recovery()) return;
  if (!loader_answered) {
    this->fail_("no_loader");
    return;
  }
  // The loader accepts exactly one generation: the one after the highest journal row ever used. STATUS
  // only reports the running image, so start at the first candidate and move up on rejection.
  this->candidate_ = (this->running_ > this->floor_ ? this->running_ : this->floor_) + 1;
  this->probes_ = 0;
  this->requested_ = false;
  this->crc_ = 0;
  this->position_ = 0;
  if (this->candidate_ > FP2_RELEASE_MAX_GENERATION)
    this->fail_("journal_exhausted");
  else
    this->state_ = State::CHECKSUM;
}

void RadarUpdater::on_install_reply(const Fp2InstallMessage &reply, bool accepted) {
  if (this->outstanding_ == 0 || reply.command != this->outstanding_ || reply.ticket != this->ticket_ ||
      reply.generation != this->candidate_)
    return;
  this->outstanding_ = 0;
  this->attempts_ = 0;
  switch (this->state_) {
    case State::ABORTING:
      this->state_ = State::RESETTING;
      break;
    case State::BEGIN:
      if (!accepted) {
        this->begun_ = false;  // a refused BEGIN opens nothing
        if (++this->probes_ >= GENERATION_PROBES) {
          this->fail_("generation_rejected");
        } else if (++this->candidate_ > FP2_RELEASE_MAX_GENERATION) {
          this->fail_("journal_exhausted");
        } else {
          this->crc_ = 0;
          this->position_ = 0;
          this->state_ = State::CHECKSUM;
        }
      } else if (reply.value > this->firmware_->bank_size() || reply.value % RadarFirmware::BLOCK_BYTES != 0) {
        this->fail_("resume_offset");
      } else {
        this->floor_ = this->candidate_;
        this->position_ = reply.value;
        this->state_ = State::BLOCKS;
      }
      break;
    case State::BLOCKS:
      if (!accepted)
        this->fail_("block_rejected");
      else if (reply.value != this->position_ + RadarFirmware::BLOCK_BYTES)
        this->fail_("bad_ack");
      else
        this->position_ += RadarFirmware::BLOCK_BYTES;
      break;
    case State::SEAL:
      if (!accepted) {
        this->fail_("seal_rejected");
      } else if (reply.value != this->firmware_->bank_size()) {
        this->fail_("bad_ack");
      } else {
        this->begun_ = false;  // armed: ABORT no longer applies, the trial takes over
        this->requested_ = false;
        this->state_ = State::TRIAL;
      }
      break;
    default:
      break;
  }
}

void RadarUpdater::on_trial(RadarTrial::State state) {
  if (!this->trial_running()) return;
  using T = RadarTrial::State;
  switch (state) {
    case T::CONFIRMED: this->state_ = State::INSTALLED; break;
    case T::ROLLED_BACK: this->state_ = State::ROLLED_BACK; break;
    case T::UNVERIFIED:
    case T::PREFLIGHT_FAILED: this->state_ = State::FAILED; this->reason_ = "rollback_unverified"; break;
    case T::RESET_FAILED: this->state_ = State::FAILED; this->reason_ = "reset_failed"; break;
    default: break;
  }
}

void RadarUpdater::refused() {
  if (this->state_ == State::RECOVERY && this->requested_)
    this->fail_("busy", false);  // nothing was started: leave the radar alone
  else if (this->state_ == State::TRIAL && this->requested_)
    this->fail_("trial_refused");
}

uint32_t RadarUpdater::percent() const {
  const uint32_t bank = this->firmware_ != nullptr && this->firmware_->bank_size() ? this->firmware_->bank_size() : 1;
  switch (this->state_) {
    case State::PROBING: return 1;
    case State::RECOVERY: return 3;
    case State::CHECKSUM: return 4;
    case State::BEGIN: return 5;
    case State::BLOCKS: return 5 + uint32_t(uint64_t(85) * this->position_ / bank);
    case State::SEAL: return 91;
    case State::TRIAL: return 95;
    case State::INSTALLED:
    case State::ROLLED_BACK:
    case State::UP_TO_DATE: return 100;
    default: return 0;
  }
}

const char *RadarUpdater::text() const {
  switch (this->state_) {
    case State::IDLE: return "idle";
    case State::PROBING: return "probing";
    case State::RECOVERY: return "recovery";
    case State::CHECKSUM:
    case State::BEGIN: return "preparing";
    case State::BLOCKS: {
      // Coarse steps keep the text sensor quiet.
      std::snprintf(this->text_, sizeof(this->text_), "uploading %u%%", unsigned(this->position_ * 10ull / (this->firmware_->bank_size()) * 10));
      return this->text_;
    }
    case State::SEAL: return "sealing";
    case State::TRIAL: return "trial";
    case State::ABORTING:
    case State::RESETTING: return "aborting";
    case State::UP_TO_DATE: return "up_to_date";
    case State::INSTALLED: return "installed";
    case State::ROLLED_BACK: return "rolled_back";
    case State::FAILED:
      std::snprintf(this->text_, sizeof(this->text_), "failed:%s", this->reason_);
      return this->text_;
  }
  return "idle";
}

}  // namespace fp2_wire
