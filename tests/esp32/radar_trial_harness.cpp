#include "radar_trial.h"

#include <cassert>

using fp2_wire::RadarTrial;
using State = RadarTrial::State;
using Action = RadarTrial::Action;

static Fp2ReleaseMessage action(RadarTrial &trial, uint32_t now, uint8_t command, uint32_t generation) {
  Fp2ReleaseMessage request{};
  assert(trial.advance(now, true, request) == Action::SEND);
  assert(request.command == command && request.generation == generation && request.frames == 0);
  uint8_t data[FP2_RELEASE_PAYLOAD];
  fp2_release_encode(data, request);
  Fp2ReleaseMessage decoded{};
  assert(fp2_release_decode(&decoded, data, sizeof(data)));
  assert(decoded.challenge == request.challenge);
  assert(!fp2_release_decode(&decoded, data, sizeof(data) - 1));
  data[4] ^= 1;
  assert(!fp2_release_decode(&decoded, data, sizeof(data)));
  return request;
}

static void reply(RadarTrial &trial, Fp2ReleaseMessage request, uint32_t at, uint32_t frames) {
  request.frames = frames;
  trial.observe(request, at);
}

static uint32_t preflight(RadarTrial &trial, uint32_t now, uint32_t previous) {
  assert(trial.start(5, previous, UINT32_MAX, now));
  auto status = action(trial, now + 1000, FP2_RELEASE_STATUS, previous);
  reply(trial, status, now + 1100, 4);
  reply(trial, status, now + 1150, 4);
  assert(trial.state() == State::PREFLIGHT);
  reply(trial, status, now + 1200, 6);
  assert(trial.state() == State::STARTING);
  Fp2ReleaseMessage no_request{};
  assert(trial.advance(now + 1201, false, no_request) == Action::RESET);
  assert(trial.state() == State::WATCHING);
  return now + 1201;
}

int main() {
  RadarTrial trial;
  Fp2ReleaseMessage no_request{};
  assert(!trial.start(0, 0, 1, 0));
  assert(!trial.start(5, 5, 1, 0));
  assert(trial.start(5, 4, 33, 0));
  assert(!trial.start(6, 4, 34, 0));
  assert(trial.advance(30000, false, no_request) == Action::NONE);
  assert(trial.state() == State::PREFLIGHT_FAILED);

  const uint32_t started = preflight(trial, 40000, 4);
  auto status = action(trial, started + 1000, FP2_RELEASE_STATUS, 5);
  assert(status.challenge == 1);
  auto wrong = status;
  wrong.generation = 4;
  reply(trial, wrong, started + 1050, 9);
  wrong = status;
  wrong.challenge = UINT32_MAX;
  reply(trial, wrong, started + 1060, 9);
  reply(trial, status, started + 1100, 1);
  assert(trial.state() == State::WATCHING);
  reply(trial, status, started + 2100, 3);
  assert(trial.state() == State::CONFIRMING);
  const auto confirmation = action(trial, started + 2200, FP2_RELEASE_CONFIRM, 5);
  reply(trial, status, started + 2300, 4);
  assert(trial.state() == State::CONFIRMING);
  reply(trial, confirmation, started + 2400, 4);
  assert(trial.state() == State::CONFIRMED);

  // The host clock wraps during this trial. A missing candidate reply still
  // causes exactly one reset and new probes require a fresh challenge.
  const uint32_t failed = preflight(trial, UINT32_MAX - 10000, 0);
  const auto stale = action(trial, failed + 1000, FP2_RELEASE_STATUS, 5);
  assert(trial.advance(failed + 29999, false, no_request) == Action::NONE);
  assert(trial.advance(failed + 30000, false, no_request) == Action::RESET);
  assert(trial.state() == State::CHECKING_ROLLBACK);
  reply(trial, stale, failed + 30100, 5);
  const auto previous = action(trial, failed + 31000, FP2_RELEASE_STATUS, 0);
  assert(previous.challenge != stale.challenge);
  reply(trial, previous, failed + 31100, 2);
  reply(trial, previous, failed + 32100, 5);
  assert(trial.state() == State::ROLLED_BACK);

  const uint32_t missing = preflight(trial, 80000, 4);
  assert(trial.advance(missing + 30000, false, no_request) == Action::RESET);
  assert(trial.advance(missing + 60000, false, no_request) == Action::NONE);
  assert(trial.state() == State::UNVERIFIED);

  assert(trial.start(5, 4, 17, 200000, true));
  assert(trial.advance(200000, false, no_request) == Action::RESET);
  assert(trial.state() == State::WATCHING);
  const auto held = action(trial, 201000, FP2_RELEASE_STATUS, 5);
  assert(held.challenge == 18);
  // Installed ESP32 fallback: STATUS requests for zero receive the actual
  // confirmed generation. Exercise the complete timeout, not just 5 seconds:
  // no RESET or CONFIRM may be generated and the API becomes idle again.
  RadarTrial status_only;
  assert(status_only.start(5, 0, 123, 300000));
  for (uint32_t t = 1000; t < 30000; t += 1000) {
    auto poll = action(status_only, 300000 + t, FP2_RELEASE_STATUS, 0);
    poll.generation = 5;
    reply(status_only, poll, 300000 + t, 22 + t / 100);
    assert(status_only.state() == State::PREFLIGHT);
  }
  assert(status_only.advance(330000, true, no_request) == Action::NONE);
  assert(status_only.state() == State::PREFLIGHT_FAILED && !status_only.active());

}
