#include "onboarding.h"

#include <cstdio>
#include <cstring>

#include <esp_flash.h>
#include <esp_random.h>
#include <esp_task_wdt.h>

#include "esphome/core/application.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace fp2_settings {
namespace {

// Two sectors at the top of the 16 MiB flash, above the factory partitions.
constexpr uint32_t FLASH_SIZE = 16u << 20;
constexpr uint32_t STORE_BASE = FLASH_SIZE - 2 * Store::SECTOR;
// Factory NVS partition (factory partition table, checked by the build).
constexpr uint32_t NVS_ADDRESS = 0x9000, NVS_SIZE = 0x8000;

bool flash_read(void *, uint32_t address, void *data, size_t size) {
  return esp_flash_read(nullptr, data, address, size) == ESP_OK;
}
bool flash_erase(void *, uint32_t address) {
  if (address < STORE_BASE || address + Store::SECTOR > FLASH_SIZE)
    return false;
  return esp_flash_erase_region(nullptr, address, Store::SECTOR) == ESP_OK;
}
bool flash_write(void *, uint32_t address, const void *data, size_t size) {
  if (address < STORE_BASE || address + size > FLASH_SIZE)
    return false;
  return esp_flash_write(nullptr, data, address, size) == ESP_OK;
}
const FlashPort PORT{flash_read, flash_erase, flash_write, nullptr};

Store s_store(STORE_BASE);
bool s_loaded = false, s_available = false;

}  // namespace

bool store_available() {
  if (!s_loaded) {
    s_loaded = true;
    uint32_t size = 0;
    s_available = esp_flash_get_size(nullptr, &size) == ESP_OK && size == FLASH_SIZE;
    if (s_available)
      s_store.load(PORT);
  }
  return s_available;
}

Store &store() {
  store_available();
  return s_store;
}

bool store_commit() { return store_available() && s_store.commit(PORT); }

// ESPHome preferences glue (storage_guard.py routes the patched ESP32
// preferences here). Only Wi-Fi and the API key persist; every other
// preference stays nonpersistent, as in earlier images.
bool preference_persistent(uint32_t key) { return key == KEY_WIFI || key == KEY_API_PSK; }

bool preference_load(uint32_t key, uint8_t *data, size_t size) {
  return preference_persistent(key) && store_available() && s_store.get(key, data, size);
}

bool preference_save(uint32_t key, const uint8_t *data, size_t size) {
  if (!preference_persistent(key) || !store_available())
    return false;
  if (!s_store.put(key, data, size))
    return false;
  if (key == KEY_WIFI && s_store.dirty()) {
    uint8_t source = WIFI_PORTAL;
    s_store.put(KEY_WIFI_SOURCE, &source, 1);
  }
  return true;
}

bool preference_sync() { return !store_available() || s_store.commit(PORT); }

FactoryNvs factory_nvs() { return FactoryNvs{&PORT, NVS_ADDRESS, NVS_SIZE}; }

}  // namespace fp2_settings

namespace esphome::fp2_onboarding {

static const char *const TAG = "fp2.onboarding";

namespace {

std::string stored_string(uint32_t key) {
  char value[fp2_settings::Store::MAX_VALUE + 1] = {};
  size_t size = 0;
  if (!fp2_settings::store().get_any(key, reinterpret_cast<uint8_t *>(value), fp2_settings::Store::MAX_VALUE, size))
    return {};
  return std::string(value, size);
}

bool valid_hostname(const std::string &name) {
  if (name.empty() || name.size() > 24 || name.front() == '-' || name.back() == '-')
    return false;
  for (char c : name)
    if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-'))
      return false;
  return true;
}

const char *wifi_source_name(uint8_t source) {
  switch (source) {
    case fp2_settings::WIFI_SEED:
      return "seed";
    case fp2_settings::WIFI_FACTORY:
      return "factory";
    case fp2_settings::WIFI_PORTAL:
      return "portal";
    default:
      return "none";
  }
}

}  // namespace

void Onboarding::setup() {
  if (!fp2_settings::store_available()) {
    ESP_LOGE(TAG, "Settings store unavailable: flash is not 16 MiB");
    this->mark_failed();
    return;
  }
  auto &store = fp2_settings::store();
  this->migrated_ = fp2_settings::migrate(store, this->seed_, fp2_settings::factory_nvs());
  this->committed_ = fp2_settings::store_commit();
  if (!this->committed_)
    ESP_LOGE(TAG, "Settings commit failed");
  this->apply_name_();
#ifdef USE_OTA
  if (this->ota_ != nullptr) {
    std::string password = stored_string(fp2_settings::KEY_OTA_PASSWORD);
    if (password.empty()) {
      // No owner password yet: a random one nobody knows keeps native OTA
      // closed until set_ota_password; released updates come over HTTPS.
      char random[33];
      for (int i = 0; i < 16; i++)
        snprintf(random + 2 * i, 3, "%02x", static_cast<unsigned>(esp_random() & 0xff));
      password = random;
    }
    this->ota_->set_auth_password(password);
  }
#endif
#ifdef USE_TEXT_SENSOR
  if (this->status_ != nullptr)
    this->status_->publish_state(this->status());
#endif
}

void Onboarding::apply_name_() {
  // ESPHome takes the node name at compile time; a generic image applies the
  // stored one (or fp2-<last 3 MAC bytes>) before mDNS, Wi-Fi and the API start.
  static char name[32], friendly[64];
  std::string stored = stored_string(fp2_settings::KEY_NAME);
  std::string stored_friendly = stored_string(fp2_settings::KEY_FRIENDLY_NAME);
  uint8_t mac[6];
  get_mac_address_raw(mac);
  if (valid_hostname(stored)) {
    snprintf(name, sizeof(name), "%s", stored.c_str());
  } else {
    snprintf(name, sizeof(name), "fp2-%02x%02x%02x", mac[3], mac[4], mac[5]);
  }
  if (!stored_friendly.empty() && stored_friendly.size() < sizeof(friendly)) {
    snprintf(friendly, sizeof(friendly), "%s", stored_friendly.c_str());
  } else {
    snprintf(friendly, sizeof(friendly), "FP2 %02X%02X%02X", mac[3], mac[4], mac[5]);
  }
  // pre_setup also subscribes this task to the watchdog; drop the first
  // subscription so the second one is not an error.
  esp_task_wdt_delete(nullptr);
  App.pre_setup(name, strlen(name), friendly, strlen(friendly));
}

std::string Onboarding::status() const {
  auto &store = fp2_settings::store();
  uint8_t source = fp2_settings::WIFI_NONE;
  store.get(fp2_settings::KEY_WIFI_SOURCE, &source, 1);
  char text[96];
  snprintf(text, sizeof(text), "schema %u; wifi %s; api key %s; ota %s%s", static_cast<unsigned>(store.schema()),
           store.has(fp2_settings::KEY_WIFI) ? wifi_source_name(source) : "none",
           store.has(fp2_settings::KEY_API_PSK) ? "stored" : "none",
           store.has(fp2_settings::KEY_OTA_PASSWORD) ? "owner" : "closed", this->committed_ ? "" : "; commit failed");
  return text;
}

void Onboarding::dump_config() {
  ESP_LOGCONFIG(TAG, "FP2 onboarding: %s; %d migration step(s) this boot", this->status().c_str(), this->migrated_);
}

bool Onboarding::set_device_name(const std::string &name, const std::string &friendly_name) {
  if (!valid_hostname(name) || friendly_name.empty() || friendly_name.size() >= 64) {
    ESP_LOGW(TAG, "Rejected name: lowercase letters, digits and '-', up to 24 characters");
    return false;
  }
  auto &store = fp2_settings::store();
  if (!store.put(fp2_settings::KEY_NAME, reinterpret_cast<const uint8_t *>(name.data()), name.size()) ||
      !store.put(fp2_settings::KEY_FRIENDLY_NAME, reinterpret_cast<const uint8_t *>(friendly_name.data()),
                 friendly_name.size()) ||
      !fp2_settings::store_commit())
    return false;
  ESP_LOGI(TAG, "Name stored; restarting");
  App.safe_reboot();
  return true;
}

bool Onboarding::set_ota_password(const std::string &password) {
  if (password.size() < 8 || password.size() > 64) {
    ESP_LOGW(TAG, "Rejected OTA password: 8 to 64 characters");
    return false;
  }
  auto &store = fp2_settings::store();
  if (!store.put(fp2_settings::KEY_OTA_PASSWORD, reinterpret_cast<const uint8_t *>(password.data()),
                 password.size()) ||
      !fp2_settings::store_commit())
    return false;
#ifdef USE_OTA
  if (this->ota_ != nullptr)
    this->ota_->set_auth_password(password);
#endif
  this->committed_ = true;
#ifdef USE_TEXT_SENSOR
  if (this->status_ != nullptr)
    this->status_->publish_state(this->status());
#endif
  return true;
}

bool Onboarding::forget_wifi() {
  auto &store = fp2_settings::store();
  store.erase(fp2_settings::KEY_WIFI);
  store.erase(fp2_settings::KEY_WIFI_SOURCE);
  if (!fp2_settings::store_commit())
    return false;
  ESP_LOGW(TAG, "Wi-Fi forgotten; restarting into the setup hotspot");
  App.safe_reboot();
  return true;
}

}  // namespace esphome::fp2_onboarding
