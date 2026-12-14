// RadarUpdater against a simulated loader and application. Argument: a firmware container (bank of a few blocks).
#include "radar_updater.h"

#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

using fp2_wire::RadarFirmware;
using fp2_wire::RadarTrial;
using fp2_wire::RadarUpdater;
using State = RadarUpdater::State;
using Action = RadarUpdater::Action;

static RadarFirmware firmware;
static std::vector<uint8_t> file;

struct Sim {
  // the radar
  uint32_t journal_top = 0;       // highest journal row ever used
  uint32_t running = 0;           // generation of the running release application, 0 if none
  bool app_answers = true;        // release application answers STATUS
  bool loader_alive = true;       // loader answers the recovery probe
  uint32_t resume = 0;            // offset the loader reports at BEGIN
  // fault injection: drop the reply to the n-th (0-based) message of a command; -1 never. Per attempt.
  int drop_command = 0;
  int drop_from = -1, drop_count = 0;
  bool reject_seal = false;
  RadarTrial::State trial_outcome = RadarTrial::State::CONFIRMED;
  // what happened
  uint32_t begin_generation = 0, begin_crc = 0, sealed_generation = 0;
  std::vector<uint32_t> begins;  // generations offered at BEGIN
  std::vector<uint8_t> bank;
  uint32_t next = 0;
  bool begun = false;
  int statuses = 0, probes = 0, resets = 0, aborts = 0, blocks = 0, messages[8] = {};
  bool trial_started = false;
  uint32_t trial_generation = 0, trial_previous = 0;
  uint32_t last_reset_at = 0;
};

static uint32_t crc_of(uint32_t generation) { return firmware.bank_crc32(generation); }

// Returns whether the loader answers; fills accepted.
static bool loader_handle(Sim &sim, const Fp2InstallMessage &m, const uint8_t *block, bool &accepted, uint32_t &value) {
  const uint32_t bank_size = firmware.bank_size();
  value = 0;
  const int index = sim.messages[m.command]++;
  const bool lost = sim.drop_command == m.command && sim.drop_from >= 0 && index >= sim.drop_from &&
                    index < sim.drop_from + sim.drop_count;
  accepted = false;
  switch (m.command) {
    case FP2_INSTALL_BEGIN:
      sim.begins.push_back(m.generation);
      if (m.generation == sim.journal_top + 1 && m.generation > sim.running) {
        accepted = true;
        sim.begun = true;
        sim.begin_generation = m.generation;
        sim.begin_crc = m.value;
        sim.bank.assign(bank_size, 0xFF);
        sim.next = sim.resume;
        for (uint32_t o = 0; o < sim.resume; o += 512) firmware.read(m.generation, o, &sim.bank[o], 512);
        value = sim.next;
      }
      break;
    case FP2_INSTALL_BLOCK:
      assert(sim.begun && m.generation == sim.begin_generation && m.value % 512 == 0 && m.value <= sim.next);
      ++sim.blocks;
      if (m.value == sim.next) {
        std::memcpy(&sim.bank[m.value], block, 512);
        sim.next += 512;
      }
      accepted = true;
      value = m.value + 512;
      break;
    case FP2_INSTALL_SEAL: {
      assert(sim.begun && sim.next == bank_size);
      uint32_t crc = 0;
      crc = fp2_wire::crc32_update(crc, sim.bank.data(), sim.bank.size());
      accepted = !sim.reject_seal && crc == sim.begin_crc && crc == crc_of(m.generation);
      for (uint32_t o = 0; o < bank_size && accepted; o += 512) {
        uint8_t expected[512];
        firmware.read(m.generation, o, expected, 512);
        accepted = std::memcmp(expected, &sim.bank[o], 512) == 0;
      }
      if (accepted) {
        sim.sealed_generation = m.generation;
        sim.journal_top = m.generation;
      }
      value = bank_size;
      break;
    }
    case FP2_INSTALL_ABORT:
      ++sim.aborts;
      sim.begun = false;
      accepted = true;
      break;
    default:
      assert(false);
  }
  return !lost;
}

// Runs the updater until it stops being active (or limit ms). Returns the final time.
static uint32_t run(RadarUpdater &updater, Sim &sim, uint32_t now, uint32_t limit = 3600000) {
  const uint32_t end = now + limit;
  uint32_t recovery_deadline = 0, trial_started_at = 0;
  bool recovery_pending = false;
  while (updater.active() && now < end) {
    if (recovery_pending && now >= recovery_deadline) {
      recovery_pending = false;
      updater.on_recovery(sim.loader_alive);
    }
    if (updater.trial_running()) {
      updater.on_trial(RadarTrial::State::WATCHING);
      if (now - trial_started_at >= 5000) updater.on_trial(sim.trial_outcome);
    }
    RadarUpdater::Step step;
    switch (updater.advance(now, true, step)) {
      case Action::SEND_STATUS: {
        ++sim.statuses;
        uint8_t payload[FP2_RELEASE_PAYLOAD];
        fp2_release_encode(payload, step.status);
        Fp2ReleaseMessage decoded{};
        assert(fp2_release_decode(&decoded, payload, sizeof(payload)) && decoded.command == FP2_RELEASE_STATUS);
        if (sim.app_answers && sim.running) updater.on_status({FP2_RELEASE_STATUS, step.status.challenge, sim.running, 99});
        break;
      }
      case Action::OPEN_RECOVERY:
        assert(step.ticket != 0 && step.ticket != 1000001 && step.ticket < 0x80000000u);
        ++sim.probes;
        recovery_pending = true;
        recovery_deadline = now + (sim.loader_alive ? 400 : 15000);
        break;
      case Action::SEND_INSTALL: {
        const Fp2InstallMessage &m = step.install;
        assert((m.command == FP2_INSTALL_BLOCK) == (step.block != nullptr));
        uint8_t payload[FP2_INSTALL_MAX_PAYLOAD];
        const size_t size = step.block ? FP2_INSTALL_MAX_PAYLOAD : FP2_INSTALL_HEADER;
        fp2_install_encode(payload, size, m);
        Fp2InstallMessage decoded{};
        assert(fp2_install_decode(&decoded, payload, size, false) && decoded.ticket == m.ticket);
        bool accepted;
        uint32_t value;
        if (loader_handle(sim, m, step.block, accepted, value)) {
          Fp2InstallMessage reply = m;
          reply.value = value;
          updater.on_install_reply(reply, accepted);
        }
        break;
      }
      case Action::START_TRIAL:
        sim.trial_started = true;
        sim.trial_generation = step.generation;
        sim.trial_previous = step.previous;
        trial_started_at = now;
        break;
      case Action::RESET:
        ++sim.resets;
        sim.last_reset_at = now;
        break;
      case Action::NONE:
        break;
    }
    now += 20;
  }
  return now;
}

static void check_bank(const Sim &sim, uint32_t generation) {
  assert(sim.bank.size() == firmware.bank_size());
  for (uint32_t o = 0; o < sim.bank.size(); o += 512) {
    uint8_t expected[512];
    firmware.read(generation, o, expected, 512);
    assert(std::memcmp(expected, &sim.bank[o], 512) == 0);
  }
}

static void happy_path_with_resume() {
  Sim sim;
  sim.journal_top = sim.running = 5;
  sim.resume = 1024;
  RadarUpdater updater;
  assert(updater.start(firmware, 0, 7, 0) == true);
  assert(updater.state() == State::PROBING);
  run(updater, sim, 0);
  assert(updater.state() == State::INSTALLED);
  assert(std::strcmp(updater.text(), "installed") == 0 && updater.percent() == 100);
  assert(sim.statuses == 1 && sim.probes == 1 && sim.resets == 0 && sim.aborts == 0);
  assert(sim.begins.size() == 1 && sim.begins[0] == 6);
  assert(sim.blocks == int(firmware.bank_size() / 512) - 2);  // blocks before the resume offset are skipped
  assert(sim.trial_started && sim.trial_generation == 6 && sim.trial_previous == 5);
  check_bank(sim, 6);
  // The loader consumed generation 6: the next install on this object starts at 7 even if the radar
  // now runs generation 5 again (rolled back trial).
  Sim again;
  again.journal_top = 7;  // a torn trial row above
  again.running = 5;
  assert(updater.start(firmware, firmware.version(), 9, 0) == true && updater.state() == State::UP_TO_DATE);
  assert(updater.start(firmware, firmware.version() + 1, 9, 0));
  run(updater, again, 0);
  assert(again.begins.size() == 2 && again.begins[0] == 7 && again.begins[1] == 8 && updater.state() == State::INSTALLED);
  assert(again.trial_generation == 8 && again.trial_previous == 5);
}

static void rejected_generations_move_up() {
  Sim sim;
  sim.running = 5;
  sim.journal_top = 8;
  RadarUpdater updater;
  assert(updater.start(firmware, 0, 3, 0));
  run(updater, sim, 0);
  assert(updater.state() == State::INSTALLED);
  assert((sim.begins == std::vector<uint32_t>{6, 7, 8, 9}));
  assert(sim.trial_generation == 9 && sim.trial_previous == 5);
  check_bank(sim, 9);
  // A loader that never accepts: give up after the probe limit, no ABORT (nothing was opened), reset.
  Sim stuck;
  stuck.running = 1;
  stuck.journal_top = 500;
  RadarUpdater other;
  other.start(firmware, 0, 3, 0);
  run(other, stuck, 0);
  assert(other.state() == State::FAILED && std::strcmp(other.text(), "failed:generation_rejected") == 0);
  assert(stuck.begins.size() == RadarUpdater::GENERATION_PROBES && stuck.aborts == 0 && stuck.resets == 1);
  // The journal ends at 2048.
  Sim last;
  last.running = last.journal_top = 2048;
  RadarUpdater full;
  full.start(firmware, 0, 3, 0);
  run(full, last, 0);
  assert(std::strcmp(full.text(), "failed:journal_exhausted") == 0 && last.begins.empty() && last.resets == 1);
}

static void factory_application_does_not_answer_the_probe() {
  Sim sim;
  sim.running = 0;
  sim.app_answers = false;
  RadarUpdater updater;
  assert(updater.start(firmware, 101, 3, 0));
  run(updater, sim, 0);
  assert(updater.state() == State::INSTALLED && sim.statuses == RadarUpdater::STATUS_TRIES);
  assert(sim.begins == std::vector<uint32_t>{1} && sim.trial_generation == 1 && sim.trial_previous == 0);
  // Version unknown and nothing answers: three probes, then the same path.
  Sim silent;
  RadarUpdater other;
  assert(other.start(firmware, 0, 3, 0));
  const uint32_t end = run(other, silent, 0);
  assert(other.state() == State::INSTALLED && silent.statuses == 3 && silent.begins == std::vector<uint32_t>{1});
  assert(end > 3000);
}

static void up_to_date_does_nothing() {
  Sim sim;
  RadarUpdater updater;
  assert(updater.start(firmware, firmware.version(), 1, 0));
  RadarUpdater::Step step;
  assert(updater.state() == State::UP_TO_DATE && !updater.active());
  assert(updater.advance(0, true, step) == Action::NONE);
  assert(std::strcmp(updater.text(), "up_to_date") == 0 && sim.begins.empty());
}

static void lost_reply_is_retried() {
  for (int command : {FP2_INSTALL_BEGIN, FP2_INSTALL_BLOCK, FP2_INSTALL_SEAL}) {
    Sim sim;
    sim.running = sim.journal_top = 2;
    sim.drop_command = command;
    sim.drop_from = command == FP2_INSTALL_BLOCK ? 3 : 0;
    sim.drop_count = 1;
    RadarUpdater updater;
    updater.start(firmware, 0, 5, 0);
    const uint32_t end = run(updater, sim, 0);
    assert(updater.state() == State::INSTALLED);
    assert(sim.aborts == 0 && sim.resets == 0);
    assert(end >= RadarUpdater::REPLY_TIMEOUT_MS);  // waited the full reply timeout before the retry
    assert(sim.messages[command] == (command == FP2_INSTALL_BLOCK ? int(firmware.bank_size() / 512) + 1 : 2));
    check_bank(sim, 3);
  }
}

static void three_timeouts_fail_abort_and_reset() {
  Sim sim;
  sim.running = sim.journal_top = 2;
  sim.drop_command = FP2_INSTALL_BLOCK;
  sim.drop_from = 2;
  sim.drop_count = 1000;
  RadarUpdater updater;
  updater.start(firmware, 0, 5, 0);
  run(updater, sim, 0);
  assert(updater.state() == State::FAILED && std::strcmp(updater.text(), "failed:timeout") == 0);
  assert(sim.messages[FP2_INSTALL_BLOCK] == 2 + 3);  // two good blocks, then three attempts at the third
  assert(sim.aborts == 1 && sim.resets == 1 && !sim.trial_started);
  // A rejected block fails at once.
  Sim rejecting;
  rejecting.running = rejecting.journal_top = 2;
  rejecting.reject_seal = true;
  RadarUpdater other;
  other.start(firmware, 0, 5, 0);
  run(other, rejecting, 0);
  assert(std::strcmp(other.text(), "failed:seal_rejected") == 0 && rejecting.aborts == 1 && rejecting.resets == 1);
  assert(!rejecting.trial_started);
}

static void silent_loader_is_no_loader() {
  Sim sim;
  sim.running = 4;
  sim.loader_alive = false;
  RadarUpdater updater;
  updater.start(firmware, 0, 5, 0);
  const uint32_t end = run(updater, sim, 0);
  assert(updater.state() == State::FAILED && std::strcmp(updater.text(), "failed:no_loader") == 0);
  assert(sim.probes == 1 && sim.begins.empty() && sim.aborts == 0 && sim.resets == 1);
  assert(end >= 15000);
}

static void trial_outcomes() {
  struct Case { RadarTrial::State outcome; State state; const char *text; };
  const Case cases[] = {
      {RadarTrial::State::ROLLED_BACK, State::ROLLED_BACK, "rolled_back"},
      {RadarTrial::State::UNVERIFIED, State::FAILED, "failed:rollback_unverified"},
      {RadarTrial::State::RESET_FAILED, State::FAILED, "failed:reset_failed"},
      {RadarTrial::State::CONFIRMED, State::INSTALLED, "installed"},
  };
  for (const Case &c : cases) {
    Sim sim;
    sim.running = sim.journal_top = 3;
    sim.trial_outcome = c.outcome;
    RadarUpdater updater;
    updater.start(firmware, 0, 5, 0);
    run(updater, sim, 0);
    assert(updater.state() == c.state && std::strcmp(updater.text(), c.text) == 0);
    assert(sim.trial_started && sim.resets == 0 && sim.aborts == 0);  // the trial resets and rolls back itself
  }
}

static void refusals_and_busy() {
  Sim sim;
  sim.running = sim.journal_top = 1;
  RadarUpdater updater;
  assert(updater.start(firmware, 0, 5, 0));
  assert(!updater.start(firmware, 0, 5, 0));  // one install at a time
  // The component could not open recovery (another operation owns the radar): nothing is touched.
  RadarUpdater::Step step;
  uint32_t now = 0;
  while (updater.advance(now, true, step) != Action::OPEN_RECOVERY) {
    now += 1000;
    updater.on_status({FP2_RELEASE_STATUS, 0, 0, 0});
    assert(now < 10000);
  }
  updater.refused();
  assert(updater.state() == State::FAILED && std::strcmp(updater.text(), "failed:busy") == 0);
  assert(updater.advance(now, true, step) == Action::NONE);
  // Refused trial start after SEAL: reset, nothing else.
  Sim late;
  late.running = late.journal_top = 1;
  RadarUpdater other;
  other.start(firmware, 0, 5, 0);
  uint32_t t = 0;
  bool recovery = false;
  for (;;) {
    if (other.waiting_for_recovery() && !recovery) { recovery = true; other.on_recovery(true); }
    const Action action = other.advance(t, true, step);
    if (action == Action::SEND_STATUS) other.on_status({FP2_RELEASE_STATUS, step.status.challenge, 1, 5});
    if (action == Action::SEND_INSTALL) {
      bool accepted;
      uint32_t value;
      loader_handle(late, step.install, step.block, accepted, value);
      Fp2InstallMessage reply = step.install;
      reply.value = value;
      other.on_install_reply(reply, accepted);
    }
    if (action == Action::START_TRIAL) break;
    t += 20;
    assert(t < 3600000);
  }
  other.refused();
  assert(other.advance(t, true, step) == Action::RESET);
  assert(other.advance(t, true, step) == Action::NONE && !other.active());
  assert(std::strcmp(other.text(), "failed:trial_refused") == 0);
}

int main(int argc, char **argv) {
  assert(argc == 2);
  FILE *f = std::fopen(argv[1], "rb");
  assert(f);
  uint8_t buffer[4096];
  size_t n;
  while ((n = std::fread(buffer, 1, sizeof(buffer), f)) > 0) file.insert(file.end(), buffer, buffer + n);
  std::fclose(f);
  assert(firmware.open(file.data(), file.size()));
  happy_path_with_resume();
  rejected_generations_move_up();
  factory_application_does_not_answer_the_probe();
  up_to_date_does_nothing();
  lost_reply_is_retried();
  three_timeouts_fail_abort_and_reset();
  silent_loader_is_no_loader();
  trial_outcomes();
  refusals_and_busy();
  std::puts("updater checks passed");
  return 0;
}
