#include "fp2.h"
#include "sleep_vitals.h"
#include "wire_frame.h"
#include "hex.h"
#include "esphome/core/hal.h"
#include "esphome/core/application.h"
#include "esphome/core/log.h"
#include <cstdio>
#ifdef USE_FP2_RADAR_RECOVERY
#include "esp_random.h"
#endif

namespace esphome::fp2 {
#ifdef USE_FP2_RADAR_RECOVERY
static const char *const TAG = "fp2";

bool FP2Component::configure_sleep_desk(int enabled) {
  if (enabled == -1) {
    ESP_LOGI(TAG, "Sleep desk orientation: enabled=%u", unsigned(this->sleep_desk_));
    return true;
  }
#ifdef USE_FP2_LOADER_INSTALL
  if (this->loader_install_ == LoaderInstall::START || this->loader_install_ == LoaderInstall::UNCERTAIN) return false;
#endif
  if (enabled < -1 || enabled > 1 || !this->allow_tx_ || this->radar_update_active_() || this->radar_trial_.active() ||
      this->upload_active_ || this->recovery_requested_ || this->recovery_held_ || this->learning_busy_() ||
      this->configuration_read_active_ || this->configuration_state_ == ConfigurationState::SENT ||
      this->configuration_state_ == ConfigurationState::QUEUED) return false;
  if (enabled >= 0) {
    this->sleep_desk_ = enabled != 0;
    this->startup_angle_sent_ = this->startup_direction_sent_ = false;
  }
  ESP_LOGI(TAG, "Sleep desk orientation: enabled=%u", unsigned(this->sleep_desk_));
  return true;
}

bool FP2Component::request_sleep_setting(int attribute) {
#ifdef USE_FP2_LOADER_INSTALL
  if (this->loader_install_ == LoaderInstall::START || this->loader_install_ == LoaderInstall::UNCERTAIN) return false;
#endif
  ::fp2_wire::Frame frame;
  if (!this->sleep_desk_ || !this->allow_tx_ || this->radar_update_active_() || this->radar_trial_.active() ||
      this->upload_active_ || this->recovery_requested_ || this->recovery_held_ ||
      this->learning_busy_() || this->configuration_read_active_ ||
      this->configuration_state_ == ConfigurationState::QUEUED || this->configuration_state_ == ConfigurationState::SENT ||
      attribute < 0 || !::fp2_commands::sleep_desk_setting(this->query_sequence_++, unsigned(attribute), frame)) return false;
  uint8_t bytes[FP2_WIRE_FRAME_OVERHEAD + 7];
  const size_t count = fp2_wire_encode(bytes, sizeof(bytes), frame.sequence, frame.operation, frame.payload.data(), frame.payload.size());
  if (count == 0) return false;
  this->write_array(bytes, count);
  return true;
}

bool FP2Component::request_radar_scene(int scene) {
#ifdef USE_FP2_LOADER_INSTALL
  if (this->loader_install_ == LoaderInstall::START || this->loader_install_ == LoaderInstall::UNCERTAIN) return false;
#endif
  // Explicit bench operation, recovery profile only: -1 reads; 0..9 writes the retained
  // scene selector and can reset the radar. ACK and fresh readback are separate.
  if (scene < -1 || scene > 9 || !this->allow_tx_ || this->radar_update_active_() || this->radar_trial_.active() ||
      this->upload_active_ || this->recovery_requested_ || this->recovery_held_ ||
      this->learning_busy_() || this->configuration_read_active_ ||
      this->configuration_state_ == ConfigurationState::QUEUED ||
      this->configuration_state_ == ConfigurationState::SENT)
    return false;
  if (this->sleep_desk_ && scene >= 0 && scene != ::fp2_wire::SleepVitals::SLEEP_SCENE) {
    this->sleep_desk_ = false;
    this->startup_angle_sent_ = this->startup_direction_sent_ = false;
  }
  const uint8_t payload[] = {fp2_attribute_high(FP2_ATTR_WORKING_MODE),
                            fp2_attribute_low(FP2_ATTR_WORKING_MODE), FP2_VALUE_BYTE,
                            static_cast<uint8_t>(scene)};
  uint8_t bytes[FP2_WIRE_FRAME_OVERHEAD + sizeof(payload)];
  const size_t count = fp2_wire_encode(bytes, sizeof(bytes), this->query_sequence_++,
      scene < 0 ? FP2_WIRE_QUERY : FP2_WIRE_WRITE, payload, scene < 0 ? 2 : sizeof(payload));
  if (count == 0) return false;
  this->write_array(bytes, count);
  return true;
}

bool FP2Component::request_radar_release_status(int generation, int ticket) {
  if (generation <= 0 || generation > FP2_RELEASE_MAX_GENERATION || ticket <= 0 ||
      !this->allow_tx_ || this->radar_update_active_() || this->radar_trial_.active() || this->upload_active_ ||
      this->recovery_requested_ || this->recovery_held_ || this->learning_busy_() ||
      this->configuration_read_active_ || this->configuration_state_ == ConfigurationState::QUEUED ||
      this->configuration_state_ == ConfigurationState::SENT)
    return false;
  const Fp2ReleaseMessage request{FP2_RELEASE_STATUS, static_cast<uint32_t>(ticket),
                                 static_cast<uint32_t>(generation), 0};
  uint8_t payload[FP2_RELEASE_PAYLOAD], frame[FP2_WIRE_FRAME_OVERHEAD + FP2_RELEASE_PAYLOAD];
  fp2_release_encode(payload, request);
  const size_t count = fp2_wire_encode(frame, sizeof(frame), this->query_sequence_++,
                                      FP2_RELEASE_WRITE, payload, sizeof(payload));
  this->write_array(frame, count);
  return true;
}

bool FP2Component::receive_radar_control_(const ::fp2_wire::Frame &frame) {
    uint16_t attribute = 0;
    uint8_t tag = 0;
    uint32_t value = 0;
    const bool scalar = ::fp2_wire::decode_scalar(frame, attribute, tag, value);
#ifdef USE_FP2_RADAR_FIRMWARE
    if (this->receive_radar_retire_(frame)) return true;
    if (scalar && attribute == FP2_ATTR_SOFTWARE_VERSION && (tag == FP2_VALUE_BYTE || tag == FP2_VALUE_WORD) &&
        (frame.operation == FP2_WIRE_RESPONSE || frame.operation == FP2_WIRE_REPORT))
      this->note_radar_version_(value);
#endif
#ifdef USE_FP2_SLEEP_VITALS
    if (scalar && attribute == FP2_ATTR_WORKING_MODE && frame.operation == FP2_WIRE_RESPONSE && value <= 9)
      this->sleep_.scene(value);
#endif
    if (scalar && frame.operation == FP2_WIRE_ACK &&
        (attribute == FP2_ATTR_INSTALLATION_ANGLE || attribute == FP2_ATTR_SENSOR_ORIENTATION ||
         attribute == FP2_ATTR_INSTALLATION_ORIENTATION || attribute == FP2_ATTR_SLEEP_ZONE_MOUNT ||
         attribute == FP2_ATTR_SLEEP_ZONE_SIZE || attribute == FP2_ATTR_ROOM_PLACEMENT || attribute == FP2_ATTR_TARGETS_ENABLED))
      ESP_LOGI(TAG, "Sleep setting reply: id=%04x status=%lu", unsigned(attribute), static_cast<unsigned long>(value));
    if (this->sleep_desk_ && scalar && attribute == FP2_ATTR_WORKING_MODE &&
        frame.operation == FP2_WIRE_RESPONSE && value != ::fp2_wire::SleepVitals::SLEEP_SCENE) {
      this->sleep_desk_ = false;
      this->startup_angle_sent_ = this->startup_direction_sent_ = false;
    }
    if (scalar && attribute == FP2_ATTR_WORKING_MODE &&
        (frame.operation == FP2_WIRE_RESPONSE || frame.operation == FP2_WIRE_ACK))
      ESP_LOGI(TAG, "Radar scene reply: operation=%u value=%lu", unsigned(frame.operation),
               static_cast<unsigned long>(value));
    if (scalar && frame.operation == FP2_WIRE_REPORT &&
        (attribute == FP2_ATTR_FALL_EVENT || attribute == FP2_ATTR_SLEEP_STATE ||
         attribute == FP2_ATTR_SLEEP_PRESENCE || attribute == FP2_ATTR_SLEEP_EVENT ||
         attribute == FP2_ATTR_BED_IN_OUT ||
         attribute == FP2_ATTR_ROOM_PRESENCE))
      ESP_LOGI(TAG, "Radar mode report: id=%04x type=%02x value=%lu", unsigned(attribute),
               unsigned(tag), static_cast<unsigned long>(value));
    const auto &p = frame.payload;
    if (frame.operation == FP2_WIRE_REPORT && p.size() >= 6 && p.size() <= 512 &&
        p[0] == fp2_attribute_high(FP2_ATTR_TARGET_SNAPSHOT) &&
        p[1] == fp2_attribute_low(FP2_ATTR_TARGET_SNAPSHOT) && p[2] == FP2_VALUE_OCTETS &&
        p.size() == size_t(5 + (uint16_t(p[3]) << 8) + p[4])) {
      for (size_t offset = 0; offset < p.size(); offset += 48) {
        char encoded[97]{};
        const size_t count = p.size() - offset < 48 ? p.size() - offset : 48;
        ::fp2_wire::encode_hex(p.data() + offset, count, encoded);
        ESP_LOGI(TAG, "Radar mode targets: sequence=%u offset=%u size=%u data=%s",
                 unsigned(frame.sequence), unsigned(offset), unsigned(p.size()), encoded);
      }
    }
    // Bench programs report progress as scalar 0xf2xx: log each change.
    if (frame.operation == FP2_WIRE_REPORT && frame.payload.size() == 7 && frame.payload[0] == 0xf2) {
      const uint32_t value = encode_uint32(frame.payload[3], frame.payload[4], frame.payload[5], frame.payload[6]);
      if (frame.payload[1] != this->bench_id_ || value != this->bench_value_)
        ESP_LOGI(TAG, "bench %02x=%08x", frame.payload[1], static_cast<unsigned>(value));
      this->bench_id_ = frame.payload[1];
      this->bench_value_ = value;
      return true;
    }
    if (fp2_install_attribute(frame.payload.data(), frame.payload.size())) {
      this->receive_radar_upload_(frame, millis());
      return true;
    }
    if (fp2_release_attribute(frame.payload.data(), frame.payload.size())) {
      Fp2ReleaseMessage reply;
      if (frame.operation == FP2_RELEASE_RESPONSE &&
          fp2_release_decode(&reply, frame.payload.data(), frame.payload.size())) {
#ifdef USE_FP2_SLEEP_VITALS
        if (reply.command == FP2_RELEASE_STATUS || reply.command == FP2_RELEASE_CONFIRM)
          this->sleep_.generation(reply.generation);
#endif
        ESP_LOGI(TAG, "Release reply: command=%u generation=%u frames=%u", static_cast<unsigned>(reply.command),
                 static_cast<unsigned>(reply.generation), static_cast<unsigned>(reply.frames));
#ifdef USE_FP2_RADAR_FIRMWARE
        this->radar_updater_.on_status(reply);
#endif
        const auto before = this->radar_trial_.state();
        this->radar_trial_.observe(reply, millis());
        if (before != this->radar_trial_.state()) this->log_radar_trial_();
      }
      return true;
    }
  return false;
}

bool FP2Component::start_radar_trial(int generation, int previous_generation) {
  if (this->radar_update_active_()) return false;
  return this->start_radar_trial_(generation, previous_generation);
}

bool FP2Component::start_radar_trial_(int generation, int previous_generation) {
#ifdef USE_FP2_LOADER_INSTALL
  if (this->loader_install_ == LoaderInstall::START || this->loader_install_ == LoaderInstall::UNCERTAIN) return false;
#endif
  if (generation <= 0 || previous_generation < 0 || this->upload_active_ || this->recovery_requested_ ||
      this->configuration_read_active_ ||
      this->configuration_state_ == ConfigurationState::QUEUED ||
      this->configuration_state_ == ConfigurationState::SENT || this->learning_busy_())
    return false;
  if (this->recovery_held_ && this->recovery_armed_generation_ != static_cast<uint32_t>(generation))
    return false;
  if (!this->radar_trial_.start(generation, previous_generation, esp_random(), millis(), this->recovery_held_))
    return false;
  this->recovery_held_ = false;
  this->recovery_armed_generation_ = 0;
  this->log_radar_trial_();
  return true;
}

bool FP2Component::upload_radar_release(const std::string &payload_hex) {
#ifdef USE_FP2_LOADER_INSTALL
  if (this->loader_install_ == LoaderInstall::START || this->loader_install_ == LoaderInstall::UNCERTAIN) return false;
#endif
  if (!this->allow_tx_ || this->radar_update_active_() || this->radar_trial_.active() || this->upload_waiting_ ||
      this->recovery_requested_ || this->configuration_read_active_ || this->configuration_state_ == ConfigurationState::QUEUED ||
      this->configuration_state_ == ConfigurationState::SENT || this->learning_busy_() ||
      payload_hex.size() % 2 != 0 || payload_hex.size() > 2 * FP2_INSTALL_MAX_PAYLOAD) {
    return false;
  }
  uint8_t payload[FP2_INSTALL_MAX_PAYLOAD];
  const size_t size = payload_hex.size() / 2;
  for (size_t i = 0; i < size; ++i) {
    const int high = ::fp2_wire::hex_nibble(payload_hex[2 * i]);
    const int low = ::fp2_wire::hex_nibble(payload_hex[2 * i + 1]);
    if (high < 0 || low < 0) return false;
    payload[i] = static_cast<uint8_t>((high << 4) | low);
  }
  Fp2InstallMessage request;
  if (!fp2_install_decode(&request, payload, size, false) ||
      request.command == FP2_INSTALL_RECOVERY_PROBE ||
      (this->upload_active_ && request.generation != this->upload_request_.generation) ||
      (!this->upload_active_ && request.command != FP2_INSTALL_BEGIN)) {
    return false;
  }
  this->transmit_install_(request, payload, size);
  return true;
}

void FP2Component::transmit_install_(const Fp2InstallMessage &request, const uint8_t *payload, size_t size) {
  uint8_t frame[FP2_WIRE_FRAME_OVERHEAD + FP2_INSTALL_MAX_PAYLOAD];
  const size_t encoded = fp2_wire_encode(frame, sizeof(frame), this->query_sequence_++,
                                        FP2_RELEASE_WRITE, payload, size);
  this->upload_request_ = request;
  this->upload_active_ = true;
  this->upload_waiting_ = true;
  this->upload_touched_ = millis();
  // The source loader's recovery receiver polls a one-byte UART buffer and
  // rescans the partial frame on every byte, which overruns near the end of
  // a 531-byte block at full speed. Pace the bytes so it keeps up.
  for (size_t i = 0; i < encoded; ++i) {
    this->write_byte(frame[i]);
    this->flush();
    delayMicroseconds(40);
    if ((i & 0x3f) == 0x3f) App.feed_wdt();
  }
  this->publish_radar_upload_(request, "waiting");
  this->last_tx_at_ = millis();
}

void FP2Component::publish_radar_upload_(const Fp2InstallMessage &message, const char *status) {
  // A firmware install sends thousands of blocks; its progress is the update entity's job.
  if (this->upload_result_sensor_ == nullptr || this->radar_update_active_()) return;
  char result[86];
  std::snprintf(result, sizeof(result), "%lu %lu %u %lu %s",
                static_cast<unsigned long>(message.ticket), static_cast<unsigned long>(message.generation),
                static_cast<unsigned>(message.command), static_cast<unsigned long>(message.value), status);
  this->upload_result_sensor_->publish_state(result);
}

void FP2Component::receive_radar_upload_(const ::fp2_wire::Frame &frame, uint32_t now) {
  Fp2InstallMessage reply;
  if (frame.operation != FP2_RELEASE_RESPONSE ||
      !fp2_install_decode(&reply, frame.payload.data(), frame.payload.size(), true)) {
    return;
  }
  const bool accepted = frame.payload[FP2_INSTALL_HEADER] == 0;
  if (reply.command == FP2_INSTALL_RECOVERY_PROBE) {
    if (this->recovery_requested_ && reply.ticket == this->recovery_ticket_ && accepted) {
      this->recovery_requested_ = false;
      this->recovery_held_ = true;
      this->publish_radar_upload_(reply, "ok");
    }
    return;
  }
  if (!this->upload_waiting_ ||
      reply.command != this->upload_request_.command ||
      reply.generation != this->upload_request_.generation || reply.ticket != this->upload_request_.ticket) {
    return;
  }
  this->upload_waiting_ = false;
  this->upload_touched_ = now;
  if (accepted && (reply.command == FP2_INSTALL_SEAL || reply.command == FP2_INSTALL_ABORT)) {
    this->pending_acks_.clear();
    this->upload_active_ = false;
  }
  if (accepted && this->recovery_held_ && reply.command == FP2_INSTALL_SEAL)
    this->recovery_armed_generation_ = reply.generation;
#ifdef USE_FP2_RADAR_FIRMWARE
  this->radar_updater_.on_install_reply(reply, accepted);
#endif
  this->publish_radar_upload_(reply, accepted ? "ok" : "rejected");
}

void FP2Component::expire_radar_upload_(uint32_t now) {
  if (this->upload_waiting_ && now - this->upload_touched_ >= 15000) {
    this->upload_waiting_ = false;
    this->publish_radar_upload_(this->upload_request_, "timeout");
  }
  if (this->upload_active_ && now - this->upload_touched_ >= 30000) {
    this->pending_acks_.clear();
    this->upload_active_ = false;
  }
}

void FP2Component::log_radar_trial_() {
  using State = ::fp2_wire::RadarTrial::State;
  switch (this->radar_trial_.state()) {
    case State::PREFLIGHT: ESP_LOGI(TAG, "Checking running radar release before trial"); break;
    case State::STARTING: break;
    case State::WATCHING: ESP_LOGI(TAG, "Waiting for candidate radar frames"); break;
    case State::CONFIRMING: ESP_LOGI(TAG, "Confirming running radar release"); break;
    case State::CHECKING_ROLLBACK: ESP_LOGW(TAG, "Radar trial timed out, checking rollback"); break;
    case State::CONFIRMED: ESP_LOGI(TAG, "Radar release confirmed"); break;
    case State::ROLLED_BACK: ESP_LOGI(TAG, "Previous radar release is processing frames"); break;
    case State::PREFLIGHT_FAILED: ESP_LOGW(TAG, "Radar trial preflight failed"); break;
    case State::UNVERIFIED: ESP_LOGW(TAG, "Radar rollback could not be verified"); break;
    case State::RESET_FAILED: ESP_LOGE(TAG, "Radar reset line did not complete its pulse"); break;
    case State::IDLE: break;
  }
}

void FP2Component::service_radar_trial_(uint32_t now) {
  using Action = ::fp2_wire::RadarTrial::Action;
  const auto before = this->radar_trial_.state();
  Fp2ReleaseMessage request;
  const Action action = this->radar_trial_.advance(now, now - this->last_tx_at_ >= 50, request);
  if (action == Action::RESET) {
    ESP_LOGI(TAG, "Radar reset request: origin=release_trial uptime_ms=%lu",
             static_cast<unsigned long>(millis()));
    if (!this->pulse_radar_reset_()) this->radar_trial_.reset_failed();
  } else if (action == Action::SEND) {
    uint8_t payload[FP2_RELEASE_PAYLOAD];
    fp2_release_encode(payload, request);
    if (this->send_frame_(this->query_sequence_++, FP2_RELEASE_WRITE, payload, sizeof(payload)))
      this->last_tx_at_ = now;
  }
  if (before != this->radar_trial_.state()) this->log_radar_trial_();
}
#endif

}  // namespace esphome::fp2
