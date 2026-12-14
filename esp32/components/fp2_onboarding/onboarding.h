#pragma once
#include <string>

#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#ifdef USE_TEXT_SENSOR
#include "esphome/components/text_sensor/text_sensor.h"
#endif
#ifdef USE_OTA
#include "esphome/components/esphome/ota/ota_esphome.h"
#endif

#include "settings_migration.h"

namespace esphome::fp2_onboarding {

// Settings that a generic image cannot carry: Wi-Fi (captive portal, or taken
// over from the factory firmware or a seeded build), the API encryption key
// (provisioned by Home Assistant), node name and OTA password. Runs before
// every network component so they see the stored values.
class Onboarding : public Component {
 public:
  float get_setup_priority() const override { return setup_priority::BUS + 100.0f; }
  void setup() override;
  void dump_config() override;

  fp2_settings::Seed &seed() { return this->seed_; }
#ifdef USE_OTA
  void set_ota(esphome::ESPHomeOTAComponent *ota) { this->ota_ = ota; }
#endif
#ifdef USE_TEXT_SENSOR
  void set_status(text_sensor::TextSensor *status) { this->status_ = status; }
#endif

  // Home Assistant actions. Each commits and reboots where the change needs it.
  bool set_device_name(const std::string &name, const std::string &friendly_name);
  bool set_ota_password(const std::string &password);
  bool forget_wifi();
  std::string status() const;

 protected:
  void apply_name_();
  fp2_settings::Seed seed_{};
#ifdef USE_OTA
  esphome::ESPHomeOTAComponent *ota_{nullptr};
#endif
#ifdef USE_TEXT_SENSOR
  text_sensor::TextSensor *status_{nullptr};
#endif
  int migrated_{0};
  bool committed_{true};
};

}  // namespace esphome::fp2_onboarding

namespace fp2_settings {
// The store behind the ESPHome preferences glue; loaded on first use.
Store &store();
bool store_available();
bool store_commit();
FactoryNvs factory_nvs();
}  // namespace fp2_settings
