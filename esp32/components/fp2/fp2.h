#pragma once

#include "esphome/core/component.h"
#include "esphome/components/uart/uart.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "protocol.h"
#include "report_names.h"
#include "esphome/core/defines.h"
#ifdef USE_FP2_TARGET_EVENTS
#include "esphome/components/api/custom_api_device.h"
#endif
#include "normal_commands.h"
#include "occupancy.h"
#ifdef USE_FP2_SLEEP_VITALS
#include "sleep_vitals.h"
#endif
#include "target_zones.h"
#include "zone_forecast.h"
#include "orientation_sensor.h"
#include "light_sensor.h"
#include "learning.h"
#include "configuration_reader.h"
#include "radar_readback.h"
#ifdef USE_FP2_RADAR_RECOVERY
#include "radar_install_wire.h"
#include "radar_trial.h"
#endif
#ifdef USE_FP2_RADAR_FIRMWARE
#include "radar_firmware.h"
#include "radar_updater.h"
#endif
#ifdef USE_FP2_LOADER_INSTALL
#include "loader_install.h"
#endif
#include <array>
#include <deque>

namespace esphome::fp2 {

#ifdef USE_FP2_RADAR_FIRMWARE
class RadarFirmwareUpdate;
#endif

// Protected UART inheritance exposes only parent registration, not TX helpers.
class FP2Component : public Component, protected uart::UARTDevice
#ifdef USE_FP2_TARGET_EVENTS
    , protected api::CustomAPIDevice
#endif
{
 public:
#ifdef USE_FP2_RADAR_RECOVERY
  bool start_radar_trial(int generation, int previous_generation);
  bool request_radar_release_status(int generation, int ticket);
  bool request_radar_scene(int scene);
  bool configure_sleep_desk(int enabled);
  bool request_sleep_setting(int attribute);
  bool reset_radar();
  bool hold_radar_reset(bool hold);
  bool open_radar_recovery(int ticket);
  bool upload_radar_release(const std::string &payload_hex);
  void set_radar_upload_result(text_sensor::TextSensor *sensor) { this->upload_result_sensor_ = sensor; }
#endif
#ifdef USE_FP2_RADAR_FIRMWARE
  // Flash-resident container; validated again here so a bad image can never start an install.
  void set_radar_firmware(const uint8_t *data, size_t size);
  void set_radar_firmware_state(text_sensor::TextSensor *sensor) { this->radar_firmware_state_ = sensor; }
  void set_radar_firmware_update(RadarFirmwareUpdate *entity) { this->radar_firmware_update_ = entity; }
  bool install_radar_firmware();
  bool radar_firmware_known() const { return this->radar_firmware_.valid(); }
  uint32_t radar_firmware_version() const { return this->radar_firmware_.version(); }
  bool radar_version_known() const { return this->radar_version_known_; }
  uint32_t radar_version() const { return this->radar_version_; }
  bool radar_updater_active() const { return this->radar_updater_.active(); }
  uint32_t radar_updater_percent() const { return this->radar_updater_.percent(); }
  // Radar 1001+: erase our release bank headers and reset into the factory application.
  bool use_factory_radar_firmware();
  const std::string &factory_radar_state() const { return this->radar_retire_state_; }
#endif
#ifdef USE_FP2_LOADER_INSTALL
  void set_loader_install_image(const ::fp2_wire::LoaderInstallImage *image) { this->loader_install_image_ = image; }
  void set_loader_install_status(text_sensor::TextSensor *sensor) { this->loader_install_status_ = sensor; }
  bool prepare_loader_install();
  bool start_loader_install();
#endif
#ifdef USE_FP2_SLEEP_VITALS
  void set_sleep_enabled(bool value) { this->sleep_.enable(value); }
  void set_sleep_sensor(uint8_t index, sensor::Sensor *sensor) {
    if (index < this->sleep_sensors_.size()) this->sleep_sensors_[index] = sensor;
  }
  void set_sleep_presence(binary_sensor::BinarySensor *sensor) { this->sleep_presence_ = sensor; }
  void set_sleep_in_bed(binary_sensor::BinarySensor *sensor) { this->sleep_in_bed_ = sensor; }
  void set_sleep_hr_status(text_sensor::TextSensor *sensor) { this->sleep_hr_status_ = sensor; }
  void set_sleep_br_status(text_sensor::TextSensor *sensor) { this->sleep_br_status_ = sensor; }
#endif
  using uart::UARTDevice::set_uart_parent;
  // Whole configuration in one radar request (release 1001 and later).
  bool read_all_configuration();
  const std::string &configuration_all() const { return this->configuration_all_; }
  std::string configuration_result() const { return this->radar_configuration_sensor_ == nullptr ? "unknown" : this->radar_configuration_sensor_->state; }
  std::string configuration_status() const { return this->configuration_status_sensor_ == nullptr ? "unknown" : this->configuration_status_sensor_->state; }
  std::string learning_status() const { return this->learning_status_sensor_ == nullptr ? "unknown" : this->learning_status_sensor_->state; }
  std::string edge_candidate() const { return this->auto_edge_candidate_sensor_ == nullptr ? "unknown" : this->auto_edge_candidate_sensor_->state; }
  void set_prelight_zones(text_sensor::TextSensor *value) { this->prelight_ = value; }
  void set_approaching_zones(text_sensor::TextSensor *value) { this->approaching_ = value; }
  void set_leaving_zones(text_sensor::TextSensor *value) { this->leaving_ = value; }
  void set_target_count(sensor::Sensor *value) { this->target_count_sensor_ = value; }
  void set_measured_tilt(sensor::Sensor *value) { this->measured_tilt_sensor_ = value; }
  void set_mounting_direction(sensor::Sensor *value) { this->mounting_direction_sensor_ = value; }
  void set_orientation_read_failures(sensor::Sensor *value) { this->orientation_failures_sensor_ = value; }
  void set_diagnostic_interval(uint32_t value) { this->diagnostic_interval_ms_ = value; }
  void set_enable_orientation(bool value) { this->enable_orientation_ = value; }
#ifdef USE_FP2_LIGHT
  void set_light_i2c_bus(i2c::I2CBus *bus) { this->light_sensor_.set_bus(bus); }
#endif
  void set_illuminance(sensor::Sensor *value) { this->illuminance_sensor_ = value; }
#ifdef USE_FP2_ORIENTATION
  void set_orientation_i2c_bus(i2c::I2CBus *bus) { this->orientation_sensor_.set_bus(bus); }
#ifdef USE_ESP32
  void set_orientation_native_i2c(i2c::InternalI2CBus *bus, uint32_t frequency) {
    this->orientation_sensor_.set_native_bus(bus, frequency);
  }
#endif
#endif
  void set_enable_native_snapshot(bool value) { this->enable_native_snapshot_ = value; }
  void set_enable_target_reports(bool value) { this->enable_target_reports_ = value; }
  void set_enable_target_events(bool value) { this->enable_target_events_ = value; }
  // Writes 0157 = true after each 0112 enable so 0117 byte 12 and 0154 carry
  // the FW1 posture classifier instead of the constant start value.
  void set_enable_posture_reports(bool value) { this->enable_posture_reports_ = value; }
  void set_zone_grid(uint8_t id, const std::vector<uint8_t> &grid);
  enum class ConfigurationState { IDLE, QUEUED, SENT, ACKNOWLEDGED, REJECTED, UNCONFIRMED };
  void set_allow_configuration(bool value) { this->allow_configuration_ = value; }
  bool read_configuration(uint32_t attribute, uint32_t zone);
  void set_radar_configuration(text_sensor::TextSensor *value) {
    this->radar_configuration_sensor_ = value;
    if (value != nullptr) value->publish_state("unknown");
  }
  bool start_learning(uint32_t attribute);
  void set_learning_status(text_sensor::TextSensor *value) { this->learning_status_sensor_ = value; this->publish_learning_(); }
  void set_auto_edge_candidate(text_sensor::TextSensor *value) { this->auto_edge_candidate_sensor_ = value; this->publish_learning_(); }
  const ::fp2_wire::Learning::State &learning_state() const { return this->learning_.state(); }
  bool configure_native_zone(uint32_t id, const std::vector<uint8_t> &map);
  bool configure_special_map(uint32_t id, const std::vector<uint8_t> &map);
  bool configure_scalar(uint32_t id, uint32_t value);
  bool configure_zone_property(uint32_t id, uint32_t zone, uint32_t value);
  // ACK means a strict same-attribute op3/status response, never observed or
  // saved configuration. Factory sequences do not universally echo requests;
  // same-attribute delayed ACKs remain ambiguous. UNCONFIRMED means unknown
  // outcome after a local2s deadline. Commands are never retried automatically.
  ConfigurationState configuration_state() const { return this->configuration_state_; }
  const ::fp2_wire::TargetSnapshot &targets() const { return this->target_zones_.latest_snapshot(); }
  bool targets_known() const { return this->target_zones_.snapshot_known(); }
  void set_allow_tx(bool value) { this->allow_tx_ = value; }
  void set_stale_timeout(uint32_t value) { this->stale_timeout_ms_ = value; }
  void set_query_interval(uint32_t value) { this->query_interval_ms_ = value; }
  void set_presence(binary_sensor::BinarySensor *value) { this->presence_sensor_ = value; }
  void add_native_zone(uint8_t id, binary_sensor::BinarySensor *value) {
    if (id >= 1 && id <= 30) this->native_zone_sensors_[id - 1] = value;
  }
  // "empty", "standing", "sitting", or "unknown" while the zone is occupied
  // without a fresh classified track inside it; needs enable_posture_reports.
  void add_native_zone_posture(uint8_t id, text_sensor::TextSensor *value) {
    if (id >= 1 && id <= 30) this->native_zone_posture_sensors_[id - 1] = value;
  }
  void set_configuration_status(text_sensor::TextSensor *value) {
    this->configuration_status_sensor_ = value;
    this->set_configuration_state_(this->configuration_state_);
  }
  void add_zone(uint8_t id, binary_sensor::BinarySensor *value) { this->zone_sensors_[id - 1] = value; }
  void setup() override;
  void loop() override;
  void dump_config() override;
  void set_received_valid_frames(sensor::Sensor *value) { this->valid_sensor_ = value; }
  void set_rejected_frames(sensor::Sensor *value) { this->rejected_sensor_ = value; }
  void set_bytes_received(sensor::Sensor *value) { this->bytes_sensor_ = value; }
  void set_last_report(text_sensor::TextSensor *value) { this->report_sensor_ = value; }
  void set_radar_traffic(binary_sensor::BinarySensor *value) { this->traffic_sensor_ = value; }

 protected:
#ifdef USE_FP2_SLEEP_VITALS
  bool receive_sleep_(const ::fp2_wire::Frame &frame, uint32_t now);
  void publish_sleep_(uint32_t now, bool packet = false);
  ::fp2_wire::SleepVitals sleep_;
  std::array<sensor::Sensor *, 6> sleep_sensors_{};
  text_sensor::TextSensor *sleep_hr_status_{nullptr}, *sleep_br_status_{nullptr};
  binary_sensor::BinarySensor *sleep_presence_{nullptr}, *sleep_in_bed_{nullptr};
  uint32_t sleep_revision_{~uint32_t(0)};
#endif
  bool desk_orientation_() const {
#ifdef USE_FP2_RADAR_RECOVERY
    return this->sleep_desk_;
#else
    return false;
#endif
  }
  uint16_t orientation_value_(bool angle) {
    return this->desk_orientation_() ? (angle ? 90 : 0) :
        (angle ? this->orientation_sensor_.tilt() : this->orientation_sensor_.direction());
  }
  void read_uart_();
  void publish_diagnostics_(uint32_t now);
  void publish_forecast_(const std::string &approaching, const std::string &leaving);
  void sync_prelight_(uint32_t now);
  void publish_targets_(const ::fp2_wire::Frame &frame);
  void set_configuration_state_(ConfigurationState state);
  text_sensor::TextSensor *configuration_status_sensor_{nullptr};
  bool send_configuration_read_(uint32_t now);
  void finish_configuration_read_(bool success, uint32_t now);
  ::fp2_wire::ConfigurationReader configuration_reader_;
  ::fp2_wire::Frame configuration_read_frame_;
  uint32_t configuration_read_attribute_{0}, configuration_read_zone_{0};
  uint32_t configuration_read_retry_at_{0};
  uint8_t configuration_read_attempts_{0};
  bool configuration_read_waiting_{false};
  bool configuration_read_active_{false};
  bool configuration_read_sending_{false};
  bool configuration_read_native_{false};
  ::fp2_wire::ConfigurationReader::Result configuration_native_result_{};
  // Read-back owner for release 1001+: one request serves the single-item read,
  // the whole-configuration read and the zone-state bootstrap together.
  bool native_readback_() const;
  bool monitor_readback_() const;
  void start_readback_(uint32_t now);
  bool send_readback_(uint32_t now);
  void poll_readback_(uint32_t now);
  void finish_readback_(uint32_t now);
  ::fp2_wire::RadarReadback readback_;
  ::fp2_wire::Frame readback_frame_;
  uint8_t readback_attempts_{0};
  bool readback_sending_{false};
  bool readback_for_configuration_{false};
  bool readback_for_all_{false};
  bool readback_for_snapshot_{false};
  std::string configuration_all_{"idle"};
  text_sensor::TextSensor *radar_configuration_sensor_{nullptr};
  bool learning_busy_() const;
  void publish_learning_();
  ::fp2_wire::Learning learning_;
  bool learning_request_dispatched_{false};
  text_sensor::TextSensor *learning_status_sensor_{nullptr};
  text_sensor::TextSensor *auto_edge_candidate_sensor_{nullptr};
  void mark_transport_unhealthy_(uint32_t now);
#ifdef USE_FP2_RADAR_RECOVERY
  bool receive_radar_control_(const ::fp2_wire::Frame &frame);
  bool radar_update_active_() const {
#ifdef USE_FP2_RADAR_FIRMWARE
    return this->radar_updater_.active();
#else
    return false;
#endif
  }
  bool start_radar_trial_(int generation, int previous_generation);
  bool open_radar_recovery_(int ticket);
  void transmit_install_(const Fp2InstallMessage &request, const uint8_t *payload, size_t size);
#ifdef USE_FP2_RADAR_FIRMWARE
  void service_radar_updater_(uint32_t now);
  void note_radar_version_(uint32_t value);
  bool receive_radar_retire_(const ::fp2_wire::Frame &frame);
  void publish_radar_firmware_state_(bool force);
  void send_radar_raw_(uint8_t operation, const uint8_t *payload, size_t size, uint32_t now);
  ::fp2_wire::RadarFirmware radar_firmware_;
  ::fp2_wire::RadarUpdater radar_updater_;
  text_sensor::TextSensor *radar_firmware_state_{nullptr};
  RadarFirmwareUpdate *radar_firmware_update_{nullptr};
  uint32_t radar_version_{0};
  bool radar_version_known_{false};
  bool radar_version_queried_{false};
  uint32_t radar_version_query_at_{0};
  bool radar_updater_was_active_{false};
  uint32_t radar_published_percent_{~uint32_t(0)};
  std::string radar_retire_state_{"idle"};
  uint32_t radar_retire_sent_at_{0};
  char radar_published_text_[40]{};
#endif
  bool pulse_radar_reset_(bool clear_rx = false);
  bool sleep_desk_{false};
  uint8_t bench_id_{0};
  uint32_t bench_value_{0};
  void service_radar_trial_(uint32_t now);
  void log_radar_trial_();
  void receive_radar_upload_(const ::fp2_wire::Frame &frame, uint32_t now);
  void expire_radar_upload_(uint32_t now);
  void service_radar_recovery_(uint32_t now);
  void publish_radar_upload_(const Fp2InstallMessage &message, const char *status);
  ::fp2_wire::RadarTrial radar_trial_;
  Fp2InstallMessage upload_request_{};
  uint32_t upload_touched_{0};
  bool upload_active_{false};
  bool upload_waiting_{false};
  bool recovery_requested_{false};
  bool recovery_held_{false};
  uint32_t recovery_timer_{0};
  uint32_t recovery_ticket_{0};
  uint32_t recovery_armed_generation_{0};
  text_sensor::TextSensor *upload_result_sensor_{nullptr};
#endif
#ifdef USE_FP2_LOADER_INSTALL
  bool loader_install_available_() const;
  bool service_loader_install_();
  void publish_loader_install_(const char *state);
  const ::fp2_wire::LoaderInstallImage *loader_install_image_{nullptr};
  text_sensor::TextSensor *loader_install_status_{nullptr};
  enum class LoaderInstall { IDLE, PREPARE, READY, START, UNCERTAIN, FINISHED };
  LoaderInstall loader_install_{LoaderInstall::IDLE};
  uint32_t loader_install_prepared_at_{0};
  uint32_t loader_install_read_retries_{0};
#endif
  bool transport_unhealthy_{false};
  void log_native_snapshot_();
  void restart_native_snapshot_(uint32_t now);
  bool send_native_snapshot_(uint32_t now);
  bool enable_native_snapshot_{false};
  ::fp2_wire::NativeSnapshotReader native_snapshot_reader_;
  ::fp2_wire::Frame native_snapshot_frame_;
  bool native_snapshot_active_{false};
  bool native_snapshot_restart_{true};
  bool native_snapshot_sending_{false};
  uint8_t native_snapshot_attempts_{0};
  uint32_t native_snapshot_retry_at_{0};
  bool queue_configuration_(::fp2_wire::Frame frame);
  bool allow_configuration_{false};
  ConfigurationState configuration_state_{ConfigurationState::IDLE};
  ::fp2_wire::Frame configuration_frame_;
  uint32_t configuration_sent_at_{0};
  void sync_occupancy_();
  void process_tx_(uint32_t now);
  void send_auxiliary_(uint32_t now);
  bool send_orientation_(uint8_t sequence, uint16_t attribute, uint32_t now, uint8_t operation = 4);
  bool send_frame_(uint8_t sequence, uint8_t operation, const uint8_t *payload, size_t size);
  struct ReverseQuery { uint8_t sequence; uint16_t attribute; uint32_t received_at; };
  std::deque<ReverseQuery> pending_reverse_;
  OrientationSensor orientation_sensor_;
  LightSensor light_sensor_;
  sensor::Sensor *illuminance_sensor_{nullptr};
  sensor::Sensor *target_count_sensor_{nullptr};
  sensor::Sensor *measured_tilt_sensor_{nullptr};
  sensor::Sensor *mounting_direction_sensor_{nullptr};
  sensor::Sensor *orientation_failures_sensor_{nullptr};
  bool enable_orientation_{false};
  bool orientation_was_ready_{false};
  bool startup_angle_sent_{false};
  bool startup_direction_sent_{false};
  uint16_t published_tilt_{0};
  uint8_t published_direction_{0};
  struct Ack { uint8_t sequence; uint16_t attribute; };
  std::deque<Ack> pending_acks_;
  ::fp2_wire::Occupancy occupancy_;
  ::fp2_wire::TargetZones target_zones_;
  ::fp2_wire::ZoneForecast forecast_;
  text_sensor::TextSensor *approaching_{nullptr}, *leaving_{nullptr};
  text_sensor::TextSensor *prelight_{nullptr};
  uint32_t published_prelight_{0};
  bool forecast_active_{false};
  std::array<bool, 30> host_zone_{};
  bool enable_target_reports_{false};
  uint32_t target_event_attempts_{0};
  uint32_t target_wire_frames_{0};
  bool enable_target_events_{false};
  bool target_enable_sent_{false};
  bool enable_posture_reports_{false};
  bool posture_enable_pending_{false};
  uint32_t last_target_enable_at_{0};
  uint32_t last_target_at_{0};
  uint32_t last_tracking_at_{0};
  uint32_t stale_timeout_ms_{90000};
  uint32_t last_health_at_{0};
  binary_sensor::BinarySensor *presence_sensor_{nullptr};
  std::array<binary_sensor::BinarySensor *, 30> zone_sensors_{};
  std::array<binary_sensor::BinarySensor *, 30> native_zone_sensors_{};
  std::array<text_sensor::TextSensor *, 30> native_zone_posture_sensors_{};
  bool allow_tx_{false};
  uint8_t query_sequence_{0};
  uint32_t query_interval_ms_{10000};
  uint32_t last_query_at_{0};
  uint32_t last_tx_at_{0};
  ::fp2_wire::Parser parser_;
  sensor::Sensor *valid_sensor_{nullptr};
  sensor::Sensor *rejected_sensor_{nullptr};
  sensor::Sensor *bytes_sensor_{nullptr};
  text_sensor::TextSensor *report_sensor_{nullptr};
  binary_sensor::BinarySensor *traffic_sensor_{nullptr};
  uint32_t bytes_received_{0};
  uint32_t started_at_{0};
  uint32_t last_publish_at_{0};
  uint32_t last_diagnostics_at_{0};
  uint32_t diagnostic_interval_ms_{1000};
  uint32_t last_valid_at_{0};
  bool seen_valid_{false};
  bool report_pending_{false};
  char report_[96]{};
};

}  // namespace esphome::fp2
