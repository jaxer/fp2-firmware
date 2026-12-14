#include "fp2.h"
#include "uart_policy.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include <algorithm>
#include <cstdio>

namespace esphome::fp2 {
static const char *const TAG = "fp2";
static constexpr size_t READ_BUDGET = 512;

void FP2Component::read_uart_() {
  ::fp2_wire::Frame frame;
  for (size_t count = 0; count < READ_BUDGET && this->available() > 0; count++) {
    uint8_t byte;
    if (!this->read_byte(&byte))
      break;
    this->bytes_received_++;
    const uint32_t rejected_before = this->parser_.rejected_frames();
    const bool complete = this->parser_.feed(byte, frame);
    if (this->parser_.rejected_frames() != rejected_before) {
      if (this->configuration_read_active_) this->finish_configuration_read_(false, millis());
      this->mark_transport_unhealthy_(millis());
      this->occupancy_.invalidate();
      this->target_zones_.invalidate();
      this->sync_occupancy_();
    }
    if (!complete)
      continue;
#ifdef USE_FP2_RADAR_RECOVERY
    if (this->receive_radar_control_(frame)) continue;
#endif
    this->last_valid_at_ = millis();
    this->seen_valid_ = true;
    if (frame.payload.size() >= 2 && frame.payload[0] == 1 && frame.payload[1] == fp2_attribute_low(FP2_ATTR_TARGET_SNAPSHOT))
      ++this->target_wire_frames_;
    if (::fp2_wire::is_readback_response(frame)) {
      if (this->readback_.ingest(frame, this->last_valid_at_)) this->finish_readback_(this->last_valid_at_);
      continue;
    }
    // Private monitor replies never become Last report data or report ACKs.
    const auto &private_payload = frame.payload;
    const bool private_raw = frame.operation == FP2_WIRE_RESPONSE && private_payload.size() >= 7 &&
        private_payload[0] == fp2_attribute_high(FP2_ATTR_SOFTWARE_VERSION) && private_payload[1] == fp2_attribute_low(FP2_ATTR_SOFTWARE_VERSION) && private_payload[2] == FP2_VALUE_LENGTH_PREFIXED &&
        private_payload[5] == 3 && private_payload[6] == 'M';
    if (private_raw) {
      if (this->configuration_read_active_) {
        if (this->configuration_read_waiting_) continue;
        if (this->configuration_reader_.ingest(frame, this->last_valid_at_)) {
          if (this->configuration_reader_.complete())
            this->finish_configuration_read_(true, this->last_valid_at_);
          else if (this->configuration_reader_.failed())
            this->finish_configuration_read_(false, this->last_valid_at_);
        }
        continue;
      }
      if (!this->transport_unhealthy_ && this->enable_native_snapshot_ && this->native_snapshot_active_ &&
          !this->native_snapshot_restart_ &&
          this->native_snapshot_reader_.ingest(frame, this->last_valid_at_) &&
          this->native_snapshot_reader_.complete()) {
        this->occupancy_.seed_native_cache(this->native_snapshot_reader_.snapshot(), this->last_valid_at_);
        this->native_snapshot_active_ = false;
        this->log_native_snapshot_();
        this->sync_occupancy_();
      }
      continue;
    }
    if ((this->enable_orientation_ || this->desk_orientation_()) && frame.operation == FP2_WIRE_QUERY && frame.payload.size() == 2) {
      const uint16_t requested = (uint16_t(frame.payload[0]) << 8) | frame.payload[1];
      if (requested == FP2_ATTR_INSTALLATION_ANGLE || requested == FP2_ATTR_SENSOR_ORIENTATION) {
        bool duplicate = false;
        for (const auto &query : this->pending_reverse_)
          duplicate |= query.sequence == frame.sequence && query.attribute == requested;
        if (!duplicate && this->pending_reverse_.size() < 16)
          this->pending_reverse_.push_back({frame.sequence, requested, this->last_valid_at_});
      }
    }
    if (this->configuration_state_ == ConfigurationState::SENT && frame.operation == FP2_WIRE_ACK &&
        frame.payload.size() == 4 && frame.payload[2] == FP2_VALUE_BYTE &&
        frame.payload[0] == this->configuration_frame_.payload[0] &&
        frame.payload[1] == this->configuration_frame_.payload[1]) {
      if (this->last_valid_at_ - this->configuration_sent_at_ >= 2000)
        this->set_configuration_state_(ConfigurationState::UNCONFIRMED);
      else
        this->set_configuration_state_(frame.payload[3] == 0 ? ConfigurationState::ACKNOWLEDGED
                                                               : ConfigurationState::REJECTED);
    }
    const bool learning_observed = this->learning_request_dispatched_ && this->learning_.observe(frame);
    const bool learning_candidate = learning_observed && frame.operation == FP2_WIRE_REPORT &&
        frame.payload.size() == 45 && frame.payload[0] == 1 && frame.payload[1] == fp2_attribute_low(FP2_ATTR_EDGE_CANDIDATE);
    if (learning_observed) {
      this->publish_learning_();
      if (frame.operation == FP2_WIRE_REPORT) this->restart_native_snapshot_(this->last_valid_at_);
    }
#ifdef USE_FP2_SLEEP_VITALS
    const bool sleep_report = this->receive_sleep_(frame, this->last_valid_at_);
#endif
    const bool occupancy_report = this->occupancy_.ingest(frame, this->last_valid_at_);
    const uint32_t target_revision = this->target_zones_.snapshot_revision();
    const bool model_target_report = this->target_zones_.ingest(frame, this->last_valid_at_);
    uint16_t attribute = 0;
    uint8_t type;
    uint32_t value;
    const bool scalar = ::fp2_wire::decode_scalar(frame, attribute, type, value);
    const bool report = frame.operation == FP2_WIRE_RESPONSE || frame.operation == FP2_WIRE_REPORT;
    const bool target_snapshot = this->target_zones_.snapshot_revision() != target_revision;
    if (target_snapshot) {
      this->last_tracking_at_ = this->last_valid_at_;
      if (model_target_report) this->last_target_at_ = this->last_valid_at_;
      attribute = FP2_ATTR_TARGET_SNAPSHOT;
      this->publish_targets_(frame);
    }
    if (learning_candidate) attribute = FP2_ATTR_EDGE_CANDIDATE;
#ifdef USE_FP2_SLEEP_VITALS
    if (sleep_report) attribute = (uint16_t(frame.payload[0]) << 8) | frame.payload[1];
#endif
    const bool occupancy_attribute = attribute == FP2_ATTR_ROOM_PRESENCE || attribute == FP2_ATTR_ZONE_EVENT;
    if (report && (
#ifdef USE_FP2_SLEEP_VITALS
        sleep_report ||
#endif
        learning_candidate || target_snapshot || (scalar && (!occupancy_attribute || occupancy_report)))) {
      // Room snapshots supervise transport health; zone events do not expire individually.
      if (occupancy_report && attribute == FP2_ATTR_ROOM_PRESENCE) {
        this->last_health_at_ = this->last_valid_at_;
        if (this->transport_unhealthy_) {
          this->transport_unhealthy_ = false;
          this->restart_native_snapshot_(this->last_valid_at_);
        }
      }
      if (this->allow_tx_ && this->pending_acks_.size() < 16)
        this->pending_acks_.push_back({frame.sequence, attribute});
    }
    if (this->last_valid_at_ - this->last_health_at_ >= this->stale_timeout_ms_)
      this->target_zones_.invalidate();
    this->sync_occupancy_();
    if (scalar) {
      const int used = std::snprintf(this->report_, sizeof(this->report_), "id=0x%04X type=0x%02X value=%lu",
                                     static_cast<unsigned>(attribute), static_cast<unsigned>(type),
                                     static_cast<unsigned long>(value));
      char label[40];
      if (report && used > 0 && size_t(used) < sizeof(this->report_) &&
          ::fp2_wire::describe_report(attribute, value, label, sizeof(label))) {
        std::snprintf(this->report_ + used, sizeof(this->report_) - used, " (%s)", label);
        ESP_LOGD(TAG, "Report 0x%04X: %s", static_cast<unsigned>(attribute), label);
      }
    } else {
      // Never expose variable-length zone, calibration, or arbitrary payload data.
      std::snprintf(this->report_, sizeof(this->report_), "op=0x%02X bytes=%u",
                    static_cast<unsigned>(frame.operation), static_cast<unsigned>(frame.payload.size()));
    }
    this->report_pending_ = true;
  }

}

void FP2Component::process_tx_(uint32_t now) {
#ifdef USE_FP2_LOADER_INSTALL
  if (this->loader_install_ == LoaderInstall::UNCERTAIN) return;
#endif
#ifdef USE_FP2_RADAR_RECOVERY
  if (this->radar_update_active_() || this->upload_active_ || this->recovery_requested_ || this->recovery_held_) return;
#endif
  this->poll_readback_(now);
  const auto learning_before = this->learning_.state().status;
  this->learning_.expire(now);
  if (this->learning_.state().status != learning_before) this->publish_learning_();
  if (this->configuration_state_ == ConfigurationState::SENT &&
      now - this->configuration_sent_at_ >= 2000)
    this->set_configuration_state_(ConfigurationState::UNCONFIRMED);
  if (!this->allow_tx_ || now - this->last_tx_at_ < 50)
    return;
  for (auto it = this->pending_reverse_.begin(); it != this->pending_reverse_.end();) {
    if (now - it->received_at > 30000)
      it = this->pending_reverse_.erase(it);
    else
      ++it;
  }
  // An overdue health query wins one send slot even under continuous reports.
  if (now - this->last_query_at_ >= this->query_interval_ms_) {
    const uint8_t payload[] = {fp2_attribute_high(FP2_ATTR_ROOM_PRESENCE), fp2_attribute_low(FP2_ATTR_ROOM_PRESENCE)};
    this->send_frame_(this->query_sequence_++, FP2_WIRE_QUERY, payload, sizeof(payload));
    this->last_query_at_ = now;
  } else {
    if (this->enable_orientation_ || this->desk_orientation_()) {
      // Actual reverse requests retain priority and their original sequence.
      for (auto it = this->pending_reverse_.begin(); it != this->pending_reverse_.end(); ++it) {
        if (!this->send_orientation_(it->sequence, it->attribute, now))
          continue;
        this->pending_reverse_.erase(it);
        return;
      }
      // The radar may already be running when the ESP boots, so its one-shot
      // angle request may never reach us. Synchronize each fresh value once.
      const uint16_t startup_attributes[] = {FP2_ATTR_INSTALLATION_ANGLE, FP2_ATTR_SENSOR_ORIENTATION};
      for (const uint16_t attribute : startup_attributes) {
        const bool sent = attribute == FP2_ATTR_INSTALLATION_ANGLE ? this->startup_angle_sent_ : this->startup_direction_sent_;
        if (!sent && this->send_orientation_(this->query_sequence_, attribute, now)) {
          this->query_sequence_++;
          return;
        }
      }
      // Factory suppresses tilt deltas within inclusive +/-4 from the last
      // published value. Its timer units are not independently established;
      // use the existing bounded TX slots, without inventing a new timer.
      const int tilt_delta = int(this->orientation_value_(true)) - int(this->published_tilt_);
      if (this->startup_angle_sent_ && (tilt_delta <= -5 || tilt_delta >= 5) &&
          this->send_orientation_(this->query_sequence_, FP2_ATTR_INSTALLATION_ANGLE, now, 5)) {
        this->query_sequence_++;
        return;
      }
      if (this->startup_direction_sent_ &&
          this->orientation_value_(false) != this->published_direction_ &&
          this->send_orientation_(this->query_sequence_, FP2_ATTR_SENSOR_ORIENTATION, now, 5)) {
        this->query_sequence_++;
        return;
      }
    }
    // Unready orientation must not prevent report-enable or ACK service.
    this->send_auxiliary_(now);
    return;
  }
  this->last_tx_at_ = now;
}

bool FP2Component::send_orientation_(uint8_t sequence, uint16_t attribute, uint32_t now, uint8_t operation) {
  const bool angle = attribute == FP2_ATTR_INSTALLATION_ANGLE;
  if (!this->desk_orientation_() && !(angle ? this->orientation_sensor_.angle_ready(now)
              : this->orientation_sensor_.orientation_ready(now)))
    return false;
  const uint16_t value = this->orientation_value_(angle);
  const uint8_t payload[] = {static_cast<uint8_t>(attribute >> 8), static_cast<uint8_t>(attribute),
                             static_cast<uint8_t>(angle ? 1 : 0),
                             static_cast<uint8_t>(angle ? value >> 8 : value), static_cast<uint8_t>(value)};
  this->restart_native_snapshot_(now);
  this->send_frame_(sequence, operation, payload, angle ? 5 : 4);
  if (angle) {
    this->startup_angle_sent_ = true;
    this->published_tilt_ = value;
  } else {
    this->startup_direction_sent_ = true;
    this->published_direction_ = static_cast<uint8_t>(value);
  }
  this->last_tx_at_ = now;
  return true;
}

void FP2Component::send_auxiliary_(uint32_t now) {
  if (this->enable_target_reports_ && this->seen_valid_ &&
             (!this->target_enable_sent_ || (now - this->last_target_enable_at_ >= 30000 &&
                                            now - this->last_tracking_at_ >= 10000))) {
    const uint8_t payload[] = {fp2_attribute_high(FP2_ATTR_TARGETS_ENABLED), fp2_attribute_low(FP2_ATTR_TARGETS_ENABLED), FP2_VALUE_BOOLEAN, 0x01};
    this->send_frame_(this->query_sequence_++, FP2_WIRE_WRITE, payload, sizeof(payload));
    this->target_enable_sent_ = true;
    this->last_target_enable_at_ = now;
    // The posture enable rides on every 0112 (re)send, one frame later.
    this->posture_enable_pending_ = this->enable_posture_reports_;
  } else if (this->posture_enable_pending_) {
    const uint8_t payload[] = {fp2_attribute_high(FP2_ATTR_POSTURE_REPORTING), fp2_attribute_low(FP2_ATTR_POSTURE_REPORTING), FP2_VALUE_BOOLEAN, 0x01};
    if (this->send_frame_(this->query_sequence_++, FP2_WIRE_WRITE, payload, sizeof(payload)))
      this->posture_enable_pending_ = false;
  } else if (!this->pending_acks_.empty()) {
    const Ack ack = this->pending_acks_.front();
    this->pending_acks_.pop_front();
    const uint8_t payload[] = {static_cast<uint8_t>(ack.attribute >> 8),
                               static_cast<uint8_t>(ack.attribute), 0, 0};
    this->send_frame_(ack.sequence, FP2_WIRE_ACK, payload, sizeof(payload));
  } else if (this->allow_configuration_ && this->configuration_state_ == ConfigurationState::QUEUED) {
    auto &frame = this->configuration_frame_;
    frame.sequence = this->query_sequence_++;
    if (!this->send_frame_(frame.sequence, frame.operation, frame.payload.data(), frame.payload.size())) return;
    const auto &payload = frame.payload;
    if (payload.size() == 4 && payload[0] == 1 && payload[2] == FP2_VALUE_BOOLEAN && payload[3] == 1 &&
        (payload[1] == fp2_attribute_low(FP2_ATTR_BACKGROUND_LEARNING) ||
         payload[1] == fp2_attribute_low(FP2_ATTR_AUTOMATIC_EDGE)))
      this->learning_request_dispatched_ = true;
    this->set_configuration_state_(ConfigurationState::SENT);
    this->configuration_sent_at_ = now;
  } else if (this->send_readback_(now)) {
    // Whole-configuration read-back (release 1001+), whichever reader started it.
  } else if (this->send_configuration_read_(now)) {
    // The sole explicit readback client owns monitor replies until terminal.
  } else if (this->send_native_snapshot_(now)) {
    // The read-only bootstrap uses only otherwise-idle send slots.
  } else {
    return;
  }
  this->last_tx_at_ = now;
}

void FP2Component::mark_transport_unhealthy_(uint32_t now) {
  if (this->transport_unhealthy_) return;
  if (this->configuration_read_active_) this->finish_configuration_read_(false, now);
  this->transport_unhealthy_ = true;
  this->restart_native_snapshot_(now);
  // Request an actual0104 health observation in the next paced health slot.
  this->last_query_at_ = now - this->query_interval_ms_;
}

bool FP2Component::send_frame_(uint8_t sequence, uint8_t operation, const uint8_t *payload, size_t size) {
  // Private encoder accepts only the exact bounded wire shapes used above.
  const bool configuration = this->allow_configuration_ &&
      this->configuration_state_ == ConfigurationState::QUEUED && operation == FP2_WIRE_WRITE &&
      sequence == this->configuration_frame_.sequence && size <= 46 &&
      size == this->configuration_frame_.payload.size() &&
      std::equal(this->configuration_frame_.payload.begin(), this->configuration_frame_.payload.end(), payload);
  const bool native_read = this->enable_native_snapshot_ && this->native_snapshot_sending_ &&
      this->native_snapshot_active_ && operation == FP2_WIRE_QUERY && size == 12 &&
      sequence == this->native_snapshot_frame_.sequence &&
      this->native_snapshot_frame_.payload.size() == size &&
      std::equal(this->native_snapshot_frame_.payload.begin(), this->native_snapshot_frame_.payload.end(), payload);
  const bool configuration_read = this->configuration_read_active_ && this->configuration_read_sending_ &&
      operation == FP2_WIRE_QUERY && size == 12 && sequence == this->configuration_read_frame_.sequence &&
      this->configuration_read_frame_.payload.size() == size &&
      std::equal(this->configuration_read_frame_.payload.begin(), this->configuration_read_frame_.payload.end(), payload);
  const bool readback = this->readback_sending_ && operation == FP2_WIRE_QUERY &&
      sequence == this->readback_frame_.sequence && fp2_readback_is_request(payload, size);
  bool trial = false;
#ifdef USE_FP2_RADAR_RECOVERY
  Fp2ReleaseMessage release;
  trial = this->radar_trial_.active() && operation == FP2_RELEASE_WRITE &&
      fp2_release_decode(&release, payload, size) && release.frames == 0;
#endif
  if (!this->allow_tx_ || !(trial || readback || configuration_read || native_read || configuration ||
      ::fp2_wire::normal_tx_allowed(operation, payload, size, this->enable_target_reports_, this->enable_orientation_ || this->desk_orientation_(),
                                    this->enable_posture_reports_)))
    return false;
  uint8_t bytes[56];
  const size_t encoded = fp2_wire_encode(bytes, sizeof(bytes), sequence, operation, payload, size);
  if (encoded == 0) return false;
  this->write_array(bytes, encoded);
  return true;
}

}  // namespace esphome::fp2
