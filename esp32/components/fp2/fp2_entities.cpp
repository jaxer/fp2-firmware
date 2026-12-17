#include "fp2.h"
#include "hex.h"
#include "esphome/core/hal.h"
#include "esphome/core/application.h"
#include "esphome/core/log.h"
#include <cmath>
#include <cstdio>
#ifdef USE_ESP32
#include "esp_ota_ops.h"
#include "esp_system.h"
#endif

namespace esphome::fp2 {
static const char *const TAG = "fp2";
static constexpr uint32_t TRAFFIC_TIMEOUT_MS = 30000;

static std::string zone_ids(uint32_t bits) {
  std::string ids;
  for (unsigned id = 1; bits; ++id, bits >>= 1) {
    if (!(bits & 1)) continue;
    if (!ids.empty()) ids += ',';
    ids += std::to_string(id);
  }
  return ids.empty() ? "none" : ids;
}

void FP2Component::sync_prelight_(uint32_t now) {
  if (!prelight_) return;
  const uint32_t zones = forecast_.prelight(now);
  if (!prelight_->has_state() || zones != published_prelight_) {
    published_prelight_ = zones;
    prelight_->publish_state(zone_ids(zones));
  }
}

void FP2Component::publish_forecast_(const std::string &approaching, const std::string &leaving) {
  if (approaching_ && (!approaching_->has_state() || approaching_->state != approaching))
    approaching_->publish_state(approaching);
  if (leaving_ && (!leaving_->has_state() || leaving_->state != leaving))
    leaving_->publish_state(leaving);
  forecast_active_ = approaching != "none" || leaving != "none";
}

void FP2Component::publish_targets_(const ::fp2_wire::Frame &frame) {
  const auto prediction = forecast_.update(targets(), last_tracking_at_);
  const auto approaching = zone_ids(prediction.approaching);
  const auto leaving = zone_ids(prediction.leaving);
  publish_forecast_(approaching, leaving);
#ifdef USE_FP2_TARGET_EVENTS
  if (!this->enable_target_events_ || !this->enable_target_reports_) return;
  // Forward the complete 0117 payload, including empty snapshots.
  std::string encoded(frame.payload.size() * 2, '\0');
  ::fp2_wire::encode_hex(frame.payload.data(), frame.payload.size(), encoded.data());
  ++this->target_event_attempts_;
  this->fire_homeassistant_event("esphome.fp2_targets", {
      {"node", std::string(App.get_name().c_str())}, {"source", "radar_uart"},
      {"approaching", approaching}, {"leaving", leaving},
      {"sequence", std::to_string(frame.sequence)}, {"payload_hex", encoded},
      {"count", std::to_string(this->target_zones_.latest_snapshot().targets.size())}});
#else
  (void) frame;
#endif
}

void FP2Component::dump_config() {
#ifdef USE_ESP32
  const auto *running = esp_ota_get_running_partition();
  const auto *selected = esp_ota_get_boot_partition();
  ESP_LOGI(TAG, "Boot partition: running=0x%06lx selected=0x%06lx reset_reason=%u",
           static_cast<unsigned long>(running ? running->address : 0),
           static_cast<unsigned long>(selected ? selected->address : 0),
           static_cast<unsigned>(esp_reset_reason()));
#endif
  const uint32_t target_packets = this->target_zones_.snapshot_revision();
  if (target_packets != 0) {
    ESP_LOGI(TAG, "Tracking telemetry: wire=%lu decoded=%lu send_attempts=%lu known=%s count=%u age_ms=%lu",
             static_cast<unsigned long>(this->target_wire_frames_), static_cast<unsigned long>(target_packets), static_cast<unsigned long>(this->target_event_attempts_),
             this->target_zones_.snapshot_known() ? "yes" : "no",
             static_cast<unsigned>(this->target_zones_.latest_snapshot().targets.size()),
             static_cast<unsigned long>(millis() - this->last_tracking_at_));
  } else {
    ESP_LOGI(TAG, "Tracking telemetry: wire=%lu decoded=0 send_attempts=%lu known=no count=unknown age_ms=unknown",
             static_cast<unsigned long>(this->target_wire_frames_), static_cast<unsigned long>(this->target_event_attempts_));
  }
  if (this->illuminance_sensor_ != nullptr) {
    ESP_LOGI(TAG, "Light sensor: status=%s, successful_reads=%lu, failed_reads=%lu, ready=%s, lux=%lu",
             this->light_sensor_.status(), static_cast<unsigned long>(this->light_sensor_.successful_reads()),
             static_cast<unsigned long>(this->light_sensor_.read_failures()),
             this->light_sensor_.ready(millis()) ? "yes" : "no",
             static_cast<unsigned long>(this->light_sensor_.lux()));
    LOG_SENSOR("  ", "Illuminance", this->illuminance_sensor_);
  }
  if (this->enable_orientation_) {
    const uint32_t now = millis();
    this->orientation_sensor_.dump_config();
    ESP_LOGI(TAG, "Orientation I2C: failed_reads=%lu, completed_batches=%lu, last_failed_register=0x%02X, last_error=%u, native_error=0x%08lX",
             static_cast<unsigned long>(this->orientation_sensor_.read_failures()),
             static_cast<unsigned long>(this->orientation_sensor_.sample_batches()),
             this->orientation_sensor_.failed_register(), this->orientation_sensor_.last_read_error(),
             static_cast<unsigned long>(this->orientation_sensor_.last_native_error()));
    const bool angle = this->orientation_sensor_.angle_ready(now);
    const bool direction = this->orientation_sensor_.orientation_ready(now);
    if (angle && direction)
      ESP_LOGI(TAG, "Measured orientation ready: tilt=%u, direction=%u",
               static_cast<unsigned>(this->orientation_sensor_.tilt()),
               static_cast<unsigned>(this->orientation_sensor_.direction()));
    else
      ESP_LOGI(TAG, "Measured orientation pending: status=%s, angle=%s, direction=%s", this->orientation_sensor_.status(), angle ? "ready" : "unknown",
               direction ? "ready" : "unknown");
  }
  this->log_native_snapshot_();
  ESP_LOGCONFIG(TAG, "Pinned-monitor native bootstrap: %s", this->enable_native_snapshot_ ? "enabled" : "disabled");
  ESP_LOGCONFIG(TAG, "Normal configuration commands: %s", this->allow_configuration_ ? "enabled" : "disabled");
  ESP_LOGCONFIG(TAG, "FP2 occupancy diagnostics; allowlisted TX: %s", this->allow_tx_ ? "enabled" : "disabled");
  LOG_BINARY_SENSOR("  ", "Room presence", this->presence_sensor_);
  for (size_t i = 0; i < this->zone_sensors_.size(); i++) {
    if (this->zone_sensors_[i] != nullptr) {
      ESP_LOGCONFIG(TAG, "  Configured zone ID: %u (%s)", static_cast<unsigned>(i + 1),
                    this->host_zone_[i] ? "host grid" : "native event");
      LOG_BINARY_SENSOR("    ", "Zone presence", this->zone_sensors_[i]);
    }
  }
  LOG_SENSOR("  ", "Valid frames", this->valid_sensor_);
  LOG_SENSOR("  ", "Rejected frames", this->rejected_sensor_);
  LOG_SENSOR("  ", "Bytes received", this->bytes_sensor_);
  LOG_TEXT_SENSOR("  ", "Last report", this->report_sensor_);
  LOG_BINARY_SENSOR("  ", "Radar traffic", this->traffic_sensor_);
}

void FP2Component::sync_occupancy_() {
  const uint32_t now = millis();
  const bool orientation_ready = !this->enable_orientation_ ||
      (this->orientation_sensor_.angle_ready(now) && this->orientation_sensor_.orientation_ready(now));
  auto sync = [orientation_ready](binary_sensor::BinarySensor *sensor, const ::fp2_wire::OccupancyState &state) {
    if (sensor == nullptr)
      return;
    if (!orientation_ready || !state.known) {
      if (sensor->has_state())
        sensor->invalidate_state();
    } else if (!sensor->has_state() || sensor->state != state.occupied) {
      sensor->publish_state(state.occupied);
    }
  };
  sync(this->presence_sensor_, this->occupancy_.room());
  if (this->target_count_sensor_ != nullptr) {
    float count = NAN;
    const auto &room = this->occupancy_.room();
    if (orientation_ready && room.known) {
      // Authoritative vacancy means zero; stale tracking while occupied means unknown.
      if (!room.occupied) count = 0;
      else if (this->target_zones_.snapshot_known() && now - this->last_tracking_at_ < 5000)
        count = this->target_zones_.latest_snapshot().targets.size();
    }
    const float previous = this->target_count_sensor_->state;
    if (!this->target_count_sensor_->has_state() ||
        !(previous == count || (std::isnan(previous) && std::isnan(count))))
      this->target_count_sensor_->publish_state(count);
  }
  for (uint8_t id = 1; id <= 30; id++) {
    sync(this->zone_sensors_[id - 1], this->host_zone_[id - 1] ? this->target_zones_.zone(id)
                                                            : this->occupancy_.zone(id));
    sync(this->native_zone_sensors_[id - 1], this->occupancy_.zone(id));
    if (auto *posture = this->native_zone_posture_sensors_[id - 1]) {
      // An empty zone has no posture; an occupied one needs a fresh classified track.
      const auto &zone = this->occupancy_.zone(id);
      const char *state = "unknown";
      if (orientation_ready && zone.known && !zone.occupied) {
        state = "empty";
      } else if (orientation_ready && zone.known && this->target_zones_.snapshot_known() &&
                 now - this->last_tracking_at_ < 5000) {
        const auto code = ::fp2_wire::posture_in_zone(this->target_zones_.latest_snapshot(), id);
        if (code != ::fp2_wire::Posture::NONE)
          state = ::fp2_wire::posture_name(static_cast<uint8_t>(code));
      }
      if (!posture->has_state() || posture->state != state) posture->publish_state(state);
    }
  }
}

void FP2Component::publish_learning_() {
  const auto &state = this->learning_.state();
  const char *status = "unknown";
  switch (state.status) {
    case ::fp2_wire::Learning::Status::UNKNOWN: break;
    case ::fp2_wire::Learning::Status::AWAITING_COMPLETION: status = "awaiting completion"; break;
    case ::fp2_wire::Learning::Status::COMPLETED: status = "completed (not persistence proof)"; break;
    case ::fp2_wire::Learning::Status::OUTCOME_UNKNOWN: status = "outcome unknown (no retry/cancel)"; break;
  }
  const char *action = state.action == ::fp2_wire::Learning::Action::BACKGROUND ? "background" :
                       state.action == ::fp2_wire::Learning::Action::AUTO_EDGE ? "auto edge" : "none";
  if (this->learning_status_sensor_ != nullptr) {
    char text[160];
    std::snprintf(text, sizeof(text), "%s: %s; ack=%s", action, status,
                  state.acknowledged ? "received (not completion)" : state.ack_failed ? "error" : "unconfirmed");
    this->learning_status_sensor_->publish_state(text);
  }
  if (this->auto_edge_candidate_sensor_ != nullptr) {
    if (!state.candidate_available) {
      this->auto_edge_candidate_sensor_->publish_state("unknown");
    } else {
      char text[81];
      ::fp2_wire::encode_hex(state.candidate.data(), state.candidate.size(), text);
      text[80] = 0;
      this->auto_edge_candidate_sensor_->publish_state(text);
    }
  }
}

void FP2Component::publish_diagnostics_(uint32_t now) {
  if (this->illuminance_sensor_ != nullptr) {
    if (this->light_sensor_.ready(now))
      this->illuminance_sensor_->publish_state(this->light_sensor_.lux());
    else if (this->illuminance_sensor_->has_state())
      this->illuminance_sensor_->publish_state(NAN);
  }
  // Secondary exports only; fast UART, occupancy, targets and health run above.
  if (now - this->last_diagnostics_at_ >= this->diagnostic_interval_ms_) {
    this->last_diagnostics_at_ = now;
    if (this->measured_tilt_sensor_ != nullptr)
      this->measured_tilt_sensor_->publish_state(this->orientation_sensor_.angle_ready(now) ? float(this->orientation_sensor_.tilt()) : NAN);
    if (this->mounting_direction_sensor_ != nullptr)
      this->mounting_direction_sensor_->publish_state(this->orientation_sensor_.orientation_ready(now) ? float(this->orientation_sensor_.direction()) : NAN);
    if (this->orientation_failures_sensor_ != nullptr)
      this->orientation_failures_sensor_->publish_state(this->orientation_sensor_.read_failures());
    if (this->valid_sensor_ != nullptr)
      this->valid_sensor_->publish_state(this->parser_.good_frames());
    if (this->rejected_sensor_ != nullptr)
      this->rejected_sensor_->publish_state(this->parser_.rejected_frames());
    if (this->bytes_sensor_ != nullptr)
      this->bytes_sensor_->publish_state(this->bytes_received_);
    if (this->report_sensor_ != nullptr && this->report_pending_) {
      this->report_sensor_->publish_state(this->report_);
      this->report_pending_ = false;
    }
  }
  if (this->traffic_sensor_ != nullptr &&
      (this->seen_valid_ || now - this->started_at_ >= TRAFFIC_TIMEOUT_MS)) {
    this->traffic_sensor_->publish_state(this->seen_valid_ && now - this->last_valid_at_ < TRAFFIC_TIMEOUT_MS);
  }
}

}  // namespace esphome::fp2
