#include "fp2.h"
#ifdef USE_FP2_RADAR_FIRMWARE
#include "radar_firmware_update.h"
#include "wire_frame.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include "esp_random.h"
#include <cstdio>
#include <cstring>
#include <string>

namespace esphome::fp2 {
static const char *const TAG = "fp2";
static constexpr uint32_t VERSION_QUERY_MS = 10000;

void FP2Component::set_radar_firmware(const uint8_t *data, size_t size) {
  if (this->radar_firmware_.open(data, size))
    ESP_LOGI(TAG, "Embedded radar firmware: version=%u bytes=%u", unsigned(this->radar_firmware_.version()),
             unsigned(size));
  else
    ESP_LOGE(TAG, "Embedded radar firmware is invalid; radar updates are disabled");
}

bool FP2Component::install_radar_firmware() {
#ifdef USE_FP2_LOADER_INSTALL
  if (this->loader_install_ == LoaderInstall::START || this->loader_install_ == LoaderInstall::UNCERTAIN) return false;
#endif
  if (!this->radar_firmware_.valid() || !this->allow_tx_ || this->radar_updater_.active() ||
      this->radar_trial_.active() || this->upload_active_ || this->upload_waiting_ || this->recovery_requested_ ||
      this->recovery_held_ || this->configuration_read_active_ ||
      this->configuration_state_ == ConfigurationState::QUEUED ||
      this->configuration_state_ == ConfigurationState::SENT || this->learning_busy_())
    return false;
  this->sleep_desk_ = false;
  const uint32_t now = millis();
  if (!this->radar_updater_.start(this->radar_firmware_, this->radar_version_known_ ? this->radar_version_ : 0,
                                  esp_random(), now))
    return false;
  ESP_LOGI(TAG, "Radar firmware install: %s", this->radar_updater_.text());
  this->publish_radar_firmware_state_(true);
  return true;
}

bool FP2Component::use_factory_radar_firmware() {
  if (!this->native_readback_() || !this->allow_tx_ || this->radar_updater_.active() ||
      this->radar_trial_.active() || this->upload_active_ || this->upload_waiting_ || this->recovery_requested_ ||
      this->recovery_held_ || this->configuration_read_active_ || this->radar_retire_state_ == "requested" ||
      this->configuration_state_ == ConfigurationState::QUEUED ||
      this->configuration_state_ == ConfigurationState::SENT || this->learning_busy_())
    return false;
  const uint32_t now = millis();
  uint8_t payload[FP2_RETIRE_REQUEST_SIZE];
  fp2_retire_request(payload);
  this->radar_retire_state_ = "requested";
  this->radar_retire_sent_at_ = now;
  this->send_radar_raw_(FP2_WIRE_WRITE, payload, sizeof(payload), now);
  ESP_LOGI(TAG, "Returning the radar to its factory application");
  return true;
}

bool FP2Component::receive_radar_retire_(const ::fp2_wire::Frame &frame) {
  if (frame.operation != FP2_WIRE_RESPONSE) return false;
  const int status = fp2_retire_status(frame.payload.data(), frame.payload.size());
  if (status < 0) return false;
  if (this->radar_retire_state_ != "requested") return true;
  if (status == FP2_RETIRE_DONE) {
    // The loader now finds no release: reset into the factory application.
    this->radar_retire_state_ = "factory";
    this->radar_version_known_ = false;
    this->radar_version_queried_ = false;
    this->pulse_radar_reset_(true);
  } else {
    this->radar_retire_state_ = "refused";
  }
  ESP_LOGI(TAG, "Return to factory radar application: %s", this->radar_retire_state_.c_str());
  this->publish_radar_firmware_state_(true);
  return true;
}

void FP2Component::note_radar_version_(uint32_t value) {
  const bool changed = !this->radar_version_known_ || this->radar_version_ != value;
  this->radar_version_ = value;
  this->radar_version_known_ = true;
  if (changed) {
    ESP_LOGI(TAG, "Radar software version: %lu", static_cast<unsigned long>(value));
    // The read-back path depends on the version: start the zone-state bootstrap again.
    this->restart_native_snapshot_(millis());
    this->publish_radar_firmware_state_(true);
  }
}

void FP2Component::send_radar_raw_(uint8_t operation, const uint8_t *payload, size_t size, uint32_t now) {
  uint8_t frame[FP2_WIRE_FRAME_OVERHEAD + FP2_RELEASE_PAYLOAD];
  if (size > FP2_RELEASE_PAYLOAD) return;
  const size_t count = fp2_wire_encode(frame, sizeof(frame), this->query_sequence_++, operation, payload, size);
  if (count == 0) return;
  this->write_array(frame, count);
  this->last_tx_at_ = now;
}

void FP2Component::service_radar_updater_(uint32_t now) {
  using Action = ::fp2_wire::RadarUpdater::Action;
  auto &updater = this->radar_updater_;
  if (this->radar_updater_was_active_ && !updater.active()) {
    // The radar runs another image now: ask what it is.
    this->radar_version_known_ = false;
    this->radar_version_queried_ = false;
    ESP_LOGI(TAG, "Radar firmware install ended: %s", updater.text());
  }
  if (this->radar_retire_state_ == "requested" && now - this->radar_retire_sent_at_ >= 3000) {
    this->radar_retire_state_ = "no_answer";
    ESP_LOGW(TAG, "Return to factory radar application: no answer");
  }
  if (updater.active()) {
    if (updater.waiting_for_recovery()) {
      if (this->recovery_held_)
        updater.on_recovery(true);
      else if (!this->recovery_requested_)
        updater.on_recovery(false);
    }
    if (updater.trial_running()) updater.on_trial(this->radar_trial_.state());
    ::fp2_wire::RadarUpdater::Step step;
    switch (updater.advance(now, now - this->last_tx_at_ >= 50, step)) {
      case Action::SEND_STATUS: {
        uint8_t payload[FP2_RELEASE_PAYLOAD];
        fp2_release_encode(payload, step.status);
        this->send_radar_raw_(FP2_RELEASE_WRITE, payload, sizeof(payload), now);
        break;
      }
      case Action::OPEN_RECOVERY:
        if (!this->open_radar_recovery_(static_cast<int>(step.ticket))) updater.refused();
        break;
      case Action::SEND_INSTALL: {
        uint8_t payload[FP2_INSTALL_MAX_PAYLOAD];
        const bool block = step.install.command == FP2_INSTALL_BLOCK && step.block != nullptr;
        const size_t size = block ? FP2_INSTALL_MAX_PAYLOAD : FP2_INSTALL_HEADER;
        fp2_install_encode(payload, size, step.install);
        if (block) std::memcpy(payload + FP2_INSTALL_HEADER, step.block, FP2_INSTALL_DATA_BYTES);
        this->transmit_install_(step.install, payload, size);
        break;
      }
      case Action::START_TRIAL:
        if (!this->start_radar_trial_(static_cast<int>(step.generation), static_cast<int>(step.previous)))
          updater.refused();
        break;
      case Action::RESET:
        ESP_LOGI(TAG, "Radar reset request: origin=radar_update uptime_ms=%lu", static_cast<unsigned long>(millis()));
        this->recovery_held_ = false;
        this->recovery_armed_generation_ = 0;
        this->upload_active_ = this->upload_waiting_ = false;
        this->pending_acks_.clear();
        if (!this->pulse_radar_reset_()) ESP_LOGE(TAG, "Radar reset line did not complete its pulse");
        break;
      case Action::NONE:
        break;
    }
  } else if (this->allow_tx_ && !this->radar_version_known_ && now >= 3000 &&
             (!this->radar_version_queried_ || now - this->radar_version_query_at_ >= VERSION_QUERY_MS) &&
             now - this->last_tx_at_ >= 50 && !this->radar_trial_.active() && !this->upload_active_ &&
             !this->recovery_requested_ && !this->recovery_held_ && !this->learning_busy_() &&
             !this->configuration_read_active_ && this->configuration_state_ != ConfigurationState::QUEUED &&
             this->configuration_state_ != ConfigurationState::SENT) {
    const uint8_t payload[] = {fp2_attribute_high(FP2_ATTR_SOFTWARE_VERSION), fp2_attribute_low(FP2_ATTR_SOFTWARE_VERSION)};
    this->send_radar_raw_(FP2_WIRE_QUERY, payload, sizeof(payload), now);
    this->radar_version_queried_ = true;
    this->radar_version_query_at_ = now;
  }
  this->radar_updater_was_active_ = updater.active();
  this->publish_radar_firmware_state_(false);
}

void FP2Component::publish_radar_firmware_state_(bool force) {
  const char *text = this->radar_updater_.text();
  const uint32_t percent = this->radar_updater_.percent();
  const bool text_changed = std::strcmp(text, this->radar_published_text_) != 0;
  if (text_changed) {
    std::snprintf(this->radar_published_text_, sizeof(this->radar_published_text_), "%s", text);
    if (this->radar_firmware_state_ != nullptr) this->radar_firmware_state_->publish_state(text);
  }
  if (this->radar_firmware_update_ != nullptr && (force || text_changed || percent != this->radar_published_percent_))
    this->radar_firmware_update_->refresh();
  this->radar_published_percent_ = percent;
}

void RadarFirmwareUpdate::perform(bool force) {
  (void) force;
  if (this->parent_ != nullptr && !this->parent_->install_radar_firmware())
    ESP_LOGW(TAG, "Radar firmware install request rejected");
  this->refresh();
}

void RadarFirmwareUpdate::refresh() {
  if (this->parent_ == nullptr || !this->parent_->radar_firmware_known()) return;
  const bool installing = this->parent_->radar_updater_active();
  const bool known = this->parent_->radar_version_known();
  const uint32_t installed = this->parent_->radar_version(), latest = this->parent_->radar_firmware_version();
  std::string current = "unknown";
  if (known) current = installed < 1000 ? "factory " + std::to_string(installed) : std::to_string(installed);
  this->update_info_.title = "Radar firmware";
  this->update_info_.latest_version = std::to_string(latest);
  this->update_info_.current_version = current;
  this->update_info_.has_progress = installing;
  this->update_info_.progress = static_cast<float>(this->parent_->radar_updater_percent());
  this->state_ = installing ? update::UPDATE_STATE_INSTALLING
                : !known    ? update::UPDATE_STATE_UNKNOWN
                : installed == latest ? update::UPDATE_STATE_NO_UPDATE
                                      : update::UPDATE_STATE_AVAILABLE;
  this->publish_state();
}

}  // namespace esphome::fp2
#endif
