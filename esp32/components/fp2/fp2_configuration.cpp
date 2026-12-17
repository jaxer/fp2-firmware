#include "fp2.h"
#include "configuration_result.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include <utility>

namespace esphome::fp2 {
static const char *const TAG = "fp2";

void FP2Component::set_zone_grid(uint8_t id, const std::vector<uint8_t> &grid) {
  if (id < 1 || id > 30 || grid.size() != 40)
    return;
  std::array<uint8_t, 40> bitmap{};
  for (size_t i = 0; i < bitmap.size(); i++)
    bitmap[i] = grid[i];
  this->host_zone_[id - 1] = this->target_zones_.configure(id, bitmap);
}

void FP2Component::set_configuration_state_(ConfigurationState state) {
  this->configuration_state_ = state;
  if (this->configuration_status_sensor_ == nullptr) return;
  const char *label = "idle";
  switch (state) {
    case ConfigurationState::IDLE: break;
    case ConfigurationState::QUEUED: label = "queued"; break;
    case ConfigurationState::SENT: label = "sent"; break;
    case ConfigurationState::ACKNOWLEDGED: label = "acknowledged (not verified/saved)"; break;
    case ConfigurationState::REJECTED: label = "rejected"; break;
    case ConfigurationState::UNCONFIRMED: label = "unconfirmed (unknown outcome)"; break;
  }
  this->configuration_status_sensor_->publish_state(label);
}

bool FP2Component::queue_configuration_(::fp2_wire::Frame frame) {
#ifdef USE_FP2_RADAR_RECOVERY
  if (this->radar_trial_.active() || this->upload_active_) return false;
#endif
  if (!this->allow_tx_ || !this->allow_configuration_ || this->learning_busy_() || this->configuration_read_active_ ||
      this->configuration_state_ == ConfigurationState::QUEUED ||
      this->configuration_state_ == ConfigurationState::SENT) return false;
  this->restart_native_snapshot_(millis());
  this->configuration_frame_ = std::move(frame);
  this->set_configuration_state_(ConfigurationState::QUEUED);
  const auto &payload = this->configuration_frame_.payload;
  if (payload[0] == 1 && payload[1] == fp2_attribute_low(FP2_ATTR_ZONE_MASK))
    this->occupancy_.invalidate_zone(payload[5]);
  else
    this->occupancy_.invalidate_zones();
  // Native setters can clear cached0142 state without a replacement report.
  // Acceptance invalidates old observations; neither the queue nor an ACK
  // claims the requested geometry is applied, saved, or vacant. Host grids
  // and the actual room observation remain independent.
  this->sync_occupancy_();
  return true;
}

bool FP2Component::read_configuration(uint32_t attribute, uint32_t zone) {
#ifdef USE_FP2_RADAR_RECOVERY
  if (this->radar_trial_.active() || this->upload_active_) return false;
#endif
  if (!this->allow_tx_ || this->configuration_read_active_ || this->learning_busy_() ||
      this->configuration_state_ == ConfigurationState::QUEUED ||
      this->configuration_state_ == ConfigurationState::SENT) return false;
  ::fp2_wire::ConfigurationReader next;
  bool valid = false;
  if (attribute == FP2_ATTR_ZONE_MASK) valid = next.start_zone(zone, millis());
  else if (zone == 0) valid = next.start_scalar(attribute, millis()) || next.start_special_map(attribute, millis());
  if (!valid) return false;
  const bool native = this->native_readback_();
  if (!native && !this->monitor_readback_()) return false;
  this->configuration_read_native_ = native;
  if (native) {
    this->configuration_read_attribute_ = attribute;
    this->configuration_read_zone_ = zone;
    this->configuration_read_attempts_ = 1;
    this->configuration_read_waiting_ = false;
    this->configuration_read_active_ = true;
    this->readback_for_configuration_ = true;
    this->start_readback_(millis());
    if (this->radar_configuration_sensor_ != nullptr) this->radar_configuration_sensor_->publish_state("reading");
    return true;
  }
  this->restart_native_snapshot_(millis());
  this->configuration_reader_ = std::move(next);
  this->configuration_read_attribute_ = attribute;
  this->configuration_read_zone_ = zone;
  this->configuration_read_attempts_ = 1;
  this->configuration_read_waiting_ = false;
  this->configuration_read_active_ = true;
  if (this->radar_configuration_sensor_ != nullptr) this->radar_configuration_sensor_->publish_state("reading");
  return true;
}

void FP2Component::finish_configuration_read_(bool success, uint32_t now) {
  if (!success) {
    if (this->configuration_read_waiting_) return;
    const auto &failed = this->configuration_reader_.result();
    ESP_LOGW(TAG, "Configuration read: failed attempt=%u requests=%lu elapsed_ms=%lu",
             unsigned(this->configuration_read_attempts_), static_cast<unsigned long>(failed.requests),
             static_cast<unsigned long>(now-failed.started_at));
    if (this->configuration_read_attempts_ < 2 && !this->configuration_read_native_) {
      // Keep exclusive ownership while waiting. Discard the entire old proof;
      // retry only this read-only getter from its pinned prefix/instance gates.
      this->configuration_reader_ = ::fp2_wire::ConfigurationReader{};
      this->configuration_read_waiting_ = true;
      this->configuration_read_retry_at_ = now + 250;
      return;
    }
  }
  this->configuration_read_waiting_ = false;
  this->configuration_read_active_ = false;
  if (this->radar_configuration_sensor_ != nullptr) {
    if (!success) {
      this->radar_configuration_sensor_->publish_state("read_failed (no result)");
    } else {
      const auto &result = this->configuration_read_native_ ? this->configuration_native_result_
                                                             : this->configuration_reader_.result();
      char text[255];
      if (::fp2_wire::format_configuration_result(result, text, sizeof(text)))
        this->radar_configuration_sensor_->publish_state(text);
      else this->radar_configuration_sensor_->publish_state("read_failed (result length)");
    }
  }
  // Readback does not invalidate observed occupancy. Resume an independent,
  // fresh bootstrap proof rather than routing a getter reply to that reader.
  this->restart_native_snapshot_(now);
}

bool FP2Component::send_configuration_read_(uint32_t now) {
  if (!this->configuration_read_active_) return false;
  if (this->configuration_read_native_) return this->send_readback_(now);
  if (this->configuration_read_waiting_) {
    if (int32_t(now-this->configuration_read_retry_at_) < 0) return false;
    this->configuration_read_waiting_ = false;
    ++this->configuration_read_attempts_;
    ::fp2_wire::ConfigurationReader next;
    const bool valid = this->configuration_read_attribute_ == FP2_ATTR_ZONE_MASK ?
        next.start_zone(this->configuration_read_zone_, now) :
        (next.start_scalar(this->configuration_read_attribute_, now) ||
         next.start_special_map(this->configuration_read_attribute_, now));
    if (!valid) { this->finish_configuration_read_(false, now); return false; }
    this->configuration_reader_ = std::move(next);
  }
  if (!this->configuration_reader_.next_request(now, this->query_sequence_, this->configuration_read_frame_)) {
    if (this->configuration_reader_.failed()) this->finish_configuration_read_(false, now);
    return false;
  }
  ++this->query_sequence_;
  this->configuration_read_sending_ = true;
  const auto &request = this->configuration_read_frame_;
  this->send_frame_(request.sequence, request.operation, request.payload.data(), request.payload.size());
  this->configuration_read_sending_ = false;
  return true;
}

bool FP2Component::learning_busy_() const {
  const auto status = this->learning_.state().status;
  return status == ::fp2_wire::Learning::Status::AWAITING_COMPLETION ||
         status == ::fp2_wire::Learning::Status::OUTCOME_UNKNOWN;
}

bool FP2Component::start_learning(uint32_t attribute) {
  ::fp2_wire::Learning::Action action;
  if (attribute == FP2_ATTR_BACKGROUND_LEARNING) action = ::fp2_wire::Learning::Action::BACKGROUND;
  else if (attribute == FP2_ATTR_AUTOMATIC_EDGE) action = ::fp2_wire::Learning::Action::AUTO_EDGE;
  else return false;
  // Stage domain changes locally: a busy or opted-out queue never changes the
  // actual learning state. There is no automatic start, cancel, apply or retry.
  auto next = this->learning_;
  ::fp2_wire::Frame request;
  if (!next.start(action, 0, millis(), 120000, request) ||
      !this->queue_configuration_(std::move(request))) return false;
  this->learning_ = std::move(next);
  this->learning_request_dispatched_ = false;
  this->publish_learning_();
  return true;
}

bool FP2Component::configure_native_zone(uint32_t id, const std::vector<uint8_t> &map) {
  ::fp2_wire::Frame frame;
  return ::fp2_commands::zone_geometry(0, id, map.data(), map.size(), frame) &&
         this->queue_configuration_(std::move(frame));
}

bool FP2Component::configure_special_map(uint32_t id, const std::vector<uint8_t> &map) {
  ::fp2_wire::Frame frame;
  return ::fp2_commands::special_map(0, id, map.data(), map.size(), frame) &&
         this->queue_configuration_(std::move(frame));
}

bool FP2Component::configure_scalar(uint32_t id, uint32_t value) {
  ::fp2_wire::Frame frame;
  return ::fp2_commands::scalar_control(0, id, value, frame) &&
         this->queue_configuration_(std::move(frame));
}

bool FP2Component::configure_zone_property(uint32_t id, uint32_t zone, uint32_t value) {
  ::fp2_wire::Frame frame;
  return ::fp2_commands::zone_property(0, id, zone, value, frame) &&
         this->queue_configuration_(std::move(frame));
}

void FP2Component::log_native_snapshot_() {
  const auto &native = this->native_snapshot_reader_.snapshot();
  if (this->native_snapshot_reader_.complete()) {
    ESP_LOGI(TAG, "Native snapshot: enabled=%s complete=yes failed=no attempts=%u requests=%lu counter_delta=%llu",
             this->enable_native_snapshot_ ? "yes" : "no", static_cast<unsigned>(this->native_snapshot_attempts_),
             static_cast<unsigned long>(native.requests),
             static_cast<unsigned long long>(native.counter_final - native.counter_baseline));
  } else {
    ESP_LOGI(TAG, "Native snapshot: enabled=%s complete=no failed=%s attempts=%u requests=%lu counter_delta=unknown",
             this->enable_native_snapshot_ ? "yes" : "no", this->native_snapshot_reader_.failed() ? "yes" : "no",
             static_cast<unsigned>(this->native_snapshot_attempts_), static_cast<unsigned long>(native.requests));
  }
}

void FP2Component::restart_native_snapshot_(uint32_t now) {
  this->forecast_.invalidate();
  this->native_snapshot_reader_.invalidate(now);
  this->native_snapshot_active_ = false;
  this->native_snapshot_restart_ = true;
  this->native_snapshot_attempts_ = 0;
  this->native_snapshot_retry_at_ = now;
}

bool FP2Component::send_native_snapshot_(uint32_t now) {
  if (!this->enable_native_snapshot_ || this->transport_unhealthy_ || this->learning_busy_() || this->configuration_read_active_ ||
      this->configuration_state_ == ConfigurationState::QUEUED ||
      this->configuration_state_ == ConfigurationState::SENT ||
      (this->enable_orientation_ && (!this->startup_angle_sent_ || !this->startup_direction_sent_ ||
       !this->orientation_sensor_.angle_ready(now) || !this->orientation_sensor_.orientation_ready(now)))) return false;
  if (this->native_snapshot_active_ && this->native_snapshot_reader_.failed()) {
    this->log_native_snapshot_();
    this->native_snapshot_active_ = false;
    this->native_snapshot_restart_ = this->native_snapshot_attempts_ < 3;
    this->native_snapshot_retry_at_ = now + 1000;
  }
  if (this->native_snapshot_restart_) {
    if (this->native_snapshot_attempts_ >= 3 || int32_t(now-this->native_snapshot_retry_at_) < 0) return false;
    this->native_snapshot_reader_.invalidate(now);
    this->native_snapshot_restart_ = false;
    this->native_snapshot_active_ = true;
    ++this->native_snapshot_attempts_;
  }
  if (!this->native_snapshot_active_) return false;
  if (this->native_readback_()) {
    if (!this->readback_for_snapshot_) {
      this->readback_for_snapshot_ = true;
      this->start_readback_(now);
    }
    return this->send_readback_(now);
  }
  if (!this->monitor_readback_()) {
    // Release 1000 answers neither the monitor nor the read-back.
    this->native_snapshot_active_ = false;
    return false;
  }
  if (!this->native_snapshot_reader_.next_request(now, this->query_sequence_, this->native_snapshot_frame_)) return false;
  this->query_sequence_++;
  this->native_snapshot_sending_ = true;
  const auto &request = this->native_snapshot_frame_;
  this->send_frame_(request.sequence, request.operation, request.payload.data(), request.payload.size());
  this->native_snapshot_sending_ = false;
  return true;
}

}  // namespace esphome::fp2
