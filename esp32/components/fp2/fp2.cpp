#include "fp2.h"
#include "esphome/core/hal.h"

namespace esphome::fp2 {
static constexpr uint32_t PUBLISH_INTERVAL_MS = 1000;

void FP2Component::setup() {
  this->started_at_ = millis();
  publish_forecast_("none", "none");
  this->last_publish_at_ = this->started_at_;
  this->last_diagnostics_at_ = this->started_at_;
  this->last_health_at_ = this->started_at_;
  this->last_tx_at_ = this->started_at_ - 50;
  this->last_query_at_ = this->started_at_ - this->query_interval_ms_;
  // No GPIO or radar initialization, or initial presence state.
  this->occupancy_.invalidate();
  this->startup_angle_sent_ = false;
  this->startup_direction_sent_ = false;
  if (this->enable_orientation_)
    this->orientation_sensor_.setup();
  if (this->illuminance_sensor_ != nullptr)
    this->light_sensor_.setup();
  this->sync_occupancy_();
}

void FP2Component::loop() {
#ifdef USE_FP2_LOADER_INSTALL
  if (this->service_loader_install_()) return;
#endif
  const uint32_t sensor_now = millis();
  if (sensor_now - this->last_health_at_ >= this->stale_timeout_ms_)
    this->mark_transport_unhealthy_(sensor_now);
  if (this->illuminance_sensor_ != nullptr)
    this->light_sensor_.loop(sensor_now);
  if (this->enable_orientation_) {
    this->orientation_sensor_.loop(sensor_now);
    const bool ready = this->orientation_sensor_.angle_ready(sensor_now) &&
                       this->orientation_sensor_.orientation_ready(sensor_now);
    if (ready != this->orientation_was_ready_)
      this->restart_native_snapshot_(sensor_now);
    if (!ready || ready != this->orientation_was_ready_) {
      this->occupancy_.invalidate();
      this->target_zones_.invalidate();
      this->sync_occupancy_();
      if (ready)
        this->last_query_at_ = sensor_now - this->query_interval_ms_;
    }
    this->orientation_was_ready_ = ready;
  }
  this->read_uart_();

  const uint32_t now = millis();
  sync_prelight_(now);
  if (!forecast_.ready() || !targets_known() || now - last_tracking_at_ >= 500) {
    forecast_.clear_tracks();
    if (forecast_active_) publish_forecast_("none", "none");
  }
#ifdef USE_FP2_SLEEP_VITALS
  this->sleep_.expire(now);
  this->publish_sleep_(now);
#endif
  if (now - this->last_health_at_ >= this->stale_timeout_ms_) {
    this->mark_transport_unhealthy_(now);
    this->occupancy_.invalidate();
    this->target_zones_.invalidate();
    this->sync_occupancy_();
  }
  if (this->occupancy_.room().known && this->occupancy_.room().occupied) {
    if (now - this->last_tracking_at_ >= 5000)
      this->target_zones_.invalidate();
    else if (now - this->last_target_at_ >= 5000)
      this->target_zones_.invalidate_geometry();
    this->sync_occupancy_();
  }
#ifdef USE_FP2_RADAR_RECOVERY
  this->expire_radar_upload_(now);
  this->service_radar_recovery_(now);
  this->service_radar_trial_(now);
#ifdef USE_FP2_RADAR_FIRMWARE
  this->service_radar_updater_(now);
#endif
#endif
  this->process_tx_(now);
  if (now - this->last_publish_at_ < PUBLISH_INTERVAL_MS)
    return;
  this->last_publish_at_ = now;
  this->publish_diagnostics_(now);
}

}  // namespace esphome::fp2
