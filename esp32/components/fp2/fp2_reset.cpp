#include "fp2.h"
#include "wire_frame.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#ifdef USE_FP2_RADAR_RECOVERY
#include "driver/gpio.h"
#endif

namespace esphome::fp2 {
#ifdef USE_FP2_RADAR_RECOVERY
static const char *const TAG = "fp2";

bool FP2Component::pulse_radar_reset_(bool clear_rx) {
#ifdef USE_FP2_SLEEP_VITALS
  this->sleep_.reset();
  this->publish_sleep_(millis());
#endif
  ESP_LOGI(TAG, "Radar reset pulse begin: uptime_ms=%lu",
           static_cast<unsigned long>(millis()));
  constexpr auto pin = GPIO_NUM_13;
  gpio_config_t config{};
  config.pin_bit_mask = UINT64_C(1) << pin;
  config.mode = GPIO_MODE_INPUT_OUTPUT_OD;
  config.pull_up_en = GPIO_PULLUP_ENABLE;
  if (gpio_set_level(pin, 1) != ESP_OK || gpio_config(&config) != ESP_OK) {
    gpio_reset_pin(pin);
    return false;
  }
  // The reset net has capacitance: give the level time to settle before
  // judging it, in both directions.
  auto settles = [](int level, uint32_t limit_ms) {
    const uint32_t started = millis();
    while (gpio_get_level(pin) != level) {
      if (millis() - started >= limit_ms) return false;
      delayMicroseconds(200);
    }
    return true;
  };
  const bool idle_high = settles(1, 20);
  const bool asserted = idle_high && gpio_set_level(pin, 0) == ESP_OK && settles(0, 20);
  if (asserted) {
    delay(10);
    if (clear_rx) {
      for (size_t remaining = this->available(); remaining; --remaining) {
        uint8_t byte;
        if (!this->read_byte(&byte)) break;
      }
    }
  }
  const bool released = gpio_set_level(pin, 1) == ESP_OK;
  const bool high = settles(1, 100);
  const bool restored = gpio_reset_pin(pin) == ESP_OK;
  if (!asserted || !released || !high || !restored) {
    ESP_LOGW(TAG, "Radar reset pulse: idle_high=%d asserted=%d released=%d high=%d restored=%d",
             idle_high, asserted, released, high, restored);
    return false;
  }

  this->pending_acks_.clear();
  this->pending_reverse_.clear();
  this->startup_angle_sent_ = false;
  this->startup_direction_sent_ = false;
  this->target_enable_sent_ = false;
  this->occupancy_.invalidate();
  this->target_zones_.invalidate();
  this->mark_transport_unhealthy_(millis());
  this->sync_occupancy_();
  ESP_LOGI(TAG, "Radar reset pulse complete: uptime_ms=%lu",
           static_cast<unsigned long>(millis()));
  return true;
}

bool FP2Component::hold_radar_reset(bool hold) {
#ifdef USE_FP2_LOADER_INSTALL
  if (this->loader_install_ == LoaderInstall::START || this->loader_install_ == LoaderInstall::UNCERTAIN) return false;
#endif
  if (this->radar_update_active_() || this->radar_trial_.active() || this->upload_active_ || this->recovery_requested_) return false;
  ESP_LOGI(TAG, "Radar reset request: origin=hold hold=%d uptime_ms=%lu", hold,
           static_cast<unsigned long>(millis()));
  constexpr auto pin = GPIO_NUM_13;
  if (hold) {
    gpio_config_t config{};
    config.pin_bit_mask = UINT64_C(1) << pin;
    config.mode = GPIO_MODE_INPUT_OUTPUT_OD;
    config.pull_up_en = GPIO_PULLUP_ENABLE;
    const bool held = gpio_set_level(pin, 0) == ESP_OK && gpio_config(&config) == ESP_OK;
    delay(5);
    ESP_LOGI(TAG, "Radar reset held: configured=%d level=%d", held, gpio_get_level(pin));
    this->bench_id_ = 0;
    return held && gpio_get_level(pin) == 0;
  }
  gpio_set_level(pin, 1);
  for (int waited = 0; waited < 100 && gpio_get_level(pin) != 1; ++waited) delay(1);
  const int level = gpio_get_level(pin);
  const bool restored = gpio_reset_pin(pin) == ESP_OK;
  ESP_LOGI(TAG, "Radar reset released: level=%d restored=%d", level, restored);
  this->pending_acks_.clear();
  this->pending_reverse_.clear();
  this->startup_angle_sent_ = false;
  this->startup_direction_sent_ = false;
  this->target_enable_sent_ = false;
  this->mark_transport_unhealthy_(millis());
  return level == 1 && restored;
}

bool FP2Component::reset_radar() {
#ifdef USE_FP2_LOADER_INSTALL
  if (this->loader_install_ == LoaderInstall::START || this->loader_install_ == LoaderInstall::UNCERTAIN) return false;
#endif
  if (this->radar_update_active_() || this->radar_trial_.active() || this->upload_active_ || this->recovery_requested_)
    return false;
  this->sleep_desk_ = false;
  this->recovery_held_ = false;
  this->recovery_armed_generation_ = 0;
  ESP_LOGI(TAG, "Radar reset request: origin=explicit uptime_ms=%lu",
           static_cast<unsigned long>(millis()));
  return this->pulse_radar_reset_();
}

bool FP2Component::open_radar_recovery(int ticket) {
  if (this->radar_update_active_()) return false;
  return this->open_radar_recovery_(ticket);
}

bool FP2Component::open_radar_recovery_(int ticket) {
#ifdef USE_FP2_LOADER_INSTALL
  if (this->loader_install_ == LoaderInstall::START || this->loader_install_ == LoaderInstall::UNCERTAIN) return false;
#endif
  if (ticket <= 0 || !this->allow_tx_ || this->radar_trial_.active() || this->upload_active_ ||
      this->recovery_requested_ || this->configuration_read_active_ ||
      this->configuration_state_ == ConfigurationState::QUEUED ||
      this->configuration_state_ == ConfigurationState::SENT || this->learning_busy_())
    return false;
  this->sleep_desk_ = false;
  this->recovery_held_ = false;
  this->recovery_armed_generation_ = 0;
  // Ticket 1000001 asks the running radar code without a reset: only a
  // loader that is still in its recovery loop answers.
  if (ticket != 1000001) {
    ESP_LOGI(TAG, "Radar reset request: origin=recovery uptime_ms=%lu",
             static_cast<unsigned long>(millis()));
    if (!this->pulse_radar_reset_()) return false;
  }
  this->recovery_ticket_ = static_cast<uint32_t>(ticket);
  this->recovery_requested_ = true;
  this->recovery_timer_ = millis();
  this->last_tx_at_ = this->recovery_timer_ - 50;
  this->publish_radar_upload_({FP2_INSTALL_RECOVERY_PROBE, 0, 0, this->recovery_ticket_}, "waiting");
  return true;
}

void FP2Component::service_radar_recovery_(uint32_t now) {
  if (!this->recovery_requested_) return;
  const Fp2InstallMessage request{FP2_INSTALL_RECOVERY_PROBE, 0, 0, this->recovery_ticket_};
  if (now - this->recovery_timer_ >= 15000) {
    this->recovery_requested_ = false;
    this->publish_radar_upload_(request, "timeout");
    return;
  }
  if (now - this->last_tx_at_ < 50) return;
  uint8_t payload[FP2_INSTALL_HEADER], frame[FP2_WIRE_FRAME_OVERHEAD + FP2_INSTALL_HEADER];
  fp2_install_encode(payload, sizeof(payload), request);
  const size_t encoded = fp2_wire_encode(frame, sizeof(frame), this->query_sequence_++,
                                        FP2_RELEASE_WRITE, payload, sizeof(payload));
  this->write_array(frame, encoded);
  this->last_tx_at_ = now;
}
#endif

}  // namespace esphome::fp2
