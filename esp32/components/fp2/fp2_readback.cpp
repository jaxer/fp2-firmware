#include "fp2.h"
#include "hex.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::fp2 {
static const char *const TAG = "fp2";

// Only images that carry radar firmware track the radar's version; the others
// keep the factory read path.
bool FP2Component::native_readback_() const {
#ifdef USE_FP2_RADAR_FIRMWARE
  return this->radar_version_known_ && this->radar_version_ >= FP2_READBACK_FIRST_VERSION;
#else
  return false;
#endif
}

bool FP2Component::monitor_readback_() const {
#ifdef USE_FP2_RADAR_FIRMWARE
  // Factory applications report versions below 1000; ours start at 1000.
  return !this->radar_version_known_ || this->radar_version_ < 1000;
#else
  return true;
#endif
}

void FP2Component::start_readback_(uint32_t now) {
  if (this->readback_.busy()) return;  // the request in flight answers every reader
  this->readback_attempts_ = 1;
  this->readback_.start(now);
}

bool FP2Component::send_readback_(uint32_t now) {
#ifdef USE_FP2_RADAR_RECOVERY
  if (this->radar_trial_.active() || this->upload_active_) return false;
#endif
  if (!this->allow_tx_ || !this->readback_.next_request(now, this->query_sequence_, this->readback_frame_)) return false;
  ++this->query_sequence_;
  this->readback_sending_ = true;
  const auto &request = this->readback_frame_;
  this->send_frame_(request.sequence, request.operation, request.payload.data(), request.payload.size());
  this->readback_sending_ = false;
  return true;
}

void FP2Component::poll_readback_(uint32_t now) {
  if (!this->readback_.expired(now) ||
      !(this->readback_for_configuration_ || this->readback_for_all_ || this->readback_for_snapshot_))
    return;
  if (this->readback_attempts_ < 2) {
    ++this->readback_attempts_;
    this->readback_.start(now);
    return;
  }
  ESP_LOGW(TAG, "Radar read-back: no answer after %u attempts", unsigned(this->readback_attempts_));
  this->finish_readback_(now);
}

void FP2Component::finish_readback_(uint32_t now) {
  const bool ok = this->readback_.complete();
  if (this->readback_for_configuration_ && this->configuration_read_active_ && this->configuration_read_native_) {
    const bool found = ok && this->readback_.result(this->configuration_read_attribute_, this->configuration_read_zone_,
                                                    this->configuration_native_result_);
    this->finish_configuration_read_(found, now);
  }
  this->readback_for_configuration_ = false;
  if (this->readback_for_all_) {
    if (ok) {
      const auto &data = this->readback_.data();
      std::string hex(data.size() * 2, '0');
      ::fp2_wire::encode_hex(data.data(), data.size(), &hex[0]);
      this->configuration_all_ = hex;
    } else {
      this->configuration_all_ = "read_failed";
    }
    this->readback_for_all_ = false;
  }
  if (ok) {
#ifdef USE_FP2_RADAR_FIRMWARE
    if (this->radar_version_known_ && this->radar_version_ >= 1002 &&
        this->configuration_state_ != ConfigurationState::QUEUED &&
        this->configuration_state_ != ConfigurationState::SENT)
      this->forecast_.configure(this->readback_.data());
#endif
    // Every answer carries the zone states; it completes the bootstrap too.
    ::fp2_wire::NativeSnapshot states;
    this->readback_.zone_states(states);
    this->occupancy_.seed_native_cache(states, now);
    this->sync_occupancy_();
    if (this->readback_for_snapshot_) ESP_LOGI(TAG, "Zone states read from the radar");
    this->native_snapshot_active_ = false;
    this->native_snapshot_restart_ = false;
  } else if (this->readback_for_snapshot_) {
    this->native_snapshot_active_ = false;
  }
  this->readback_for_snapshot_ = false;
}

bool FP2Component::read_all_configuration() {
#ifdef USE_FP2_RADAR_RECOVERY
  if (this->radar_trial_.active() || this->upload_active_) return false;
#endif
  if (!this->allow_tx_ || !this->native_readback_() || this->learning_busy_() ||
      this->configuration_state_ == ConfigurationState::QUEUED ||
      this->configuration_state_ == ConfigurationState::SENT) return false;
  this->configuration_all_ = "reading";
  this->readback_for_all_ = true;
  this->start_readback_(millis());
  return true;
}
}  // namespace esphome::fp2
