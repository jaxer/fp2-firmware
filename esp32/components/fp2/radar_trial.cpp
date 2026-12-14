#include "radar_trial.h"

namespace fp2_wire {

static constexpr uint32_t PROBE_MS = 1000;
static constexpr uint32_t DEADLINE_MS = 30000;

bool RadarTrial::active() const {
  return this->state_ == State::PREFLIGHT || this->state_ == State::STARTING ||
         this->state_ == State::WATCHING || this->state_ == State::CONFIRMING ||
         this->state_ == State::CHECKING_ROLLBACK;
}

bool RadarTrial::start(uint32_t generation, uint32_t previous, uint32_t challenge, uint32_t now,
                       bool loader_held) {
  if (this->active() || generation == 0 || generation > FP2_RELEASE_MAX_GENERATION ||
      previous >= generation || challenge == 0)
    return false;
  this->generation_ = generation;
  this->previous_ = previous;
  this->challenge_ = challenge;
  this->started_at_ = now;
  this->last_sent_at_ = now;
  this->first_frames_ = 0;
  this->state_ = loader_held ? State::STARTING : State::PREFLIGHT;
  return true;
}

void RadarTrial::begin_boot(State state, uint32_t now) {
  this->state_ = state;
  this->started_at_ = now;
  this->last_sent_at_ = now;
  this->first_frames_ = 0;
  if (++this->challenge_ == 0)
    ++this->challenge_;
}

RadarTrial::Action RadarTrial::advance(uint32_t now, bool can_send, Fp2ReleaseMessage &request) {
  if (!this->active())
    return Action::NONE;
  if (this->state_ == State::STARTING) {
    this->begin_boot(State::WATCHING, now);
    return Action::RESET;
  }
  const bool preflight = this->state_ == State::PREFLIGHT;
  const bool checking = this->state_ == State::CHECKING_ROLLBACK;
  if (now - this->started_at_ >= DEADLINE_MS) {
    if (preflight || checking) {
      this->state_ = preflight ? State::PREFLIGHT_FAILED : State::UNVERIFIED;
      return Action::NONE;
    }
    this->begin_boot(State::CHECKING_ROLLBACK, now);
    return Action::RESET;
  }
  if (!can_send || now - this->last_sent_at_ < PROBE_MS)
    return Action::NONE;

  this->last_sent_at_ = now;
  request.command = this->state_ == State::CONFIRMING ? FP2_RELEASE_CONFIRM : FP2_RELEASE_STATUS;
  request.challenge = this->challenge_;
  request.generation = preflight || checking ? this->previous_ : this->generation_;
  request.frames = 0;
  return Action::SEND;
}

void RadarTrial::observe(const Fp2ReleaseMessage &response, uint32_t now) {
  if (!this->active() || this->state_ == State::STARTING || now - this->started_at_ >= DEADLINE_MS ||
      response.challenge != this->challenge_ || response.frames == 0)
    return;
  const bool preflight = this->state_ == State::PREFLIGHT;
  const bool checking = this->state_ == State::CHECKING_ROLLBACK;
  const uint32_t expected = preflight || checking ? this->previous_ : this->generation_;
  if (response.generation != expected)
    return;

  if (this->state_ == State::CONFIRMING) {
    if (response.command == FP2_RELEASE_CONFIRM && response.frames > this->first_frames_)
      this->state_ = State::CONFIRMED;
    return;
  }
  if (response.command != FP2_RELEASE_STATUS)
    return;
  if (this->first_frames_ == 0) {
    this->first_frames_ = response.frames;
  } else if (response.frames > this->first_frames_) {
    this->state_ = preflight ? State::STARTING : (checking ? State::ROLLED_BACK : State::CONFIRMING);
  }
}

}  // namespace fp2_wire
