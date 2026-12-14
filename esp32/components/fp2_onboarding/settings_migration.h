#pragma once
#include <cstdint>
#include <string>

#include "settings_store.h"

// Versioned settings migrations. Every boot runs the steps from the stored
// schema up to CURRENT_SCHEMA once, then commits. A later image that changes a
// record's layout adds a step here; an older image never lowers the schema and
// ignores keys it does not know.
namespace fp2_settings {

// Keys equal to ESPHome's preference ids are served to ESPHome unchanged
// (settings_preferences.cpp); the rest belong to the onboarding component.
enum Key : uint32_t {
  KEY_NAME = 1,          // node name, hostname
  KEY_FRIENDLY_NAME = 2, // name shown in Home Assistant
  KEY_OTA_PASSWORD = 3,  // native OTA password
  KEY_WIFI_SOURCE = 4,   // u8 WifiSource
  KEY_API_PSK = 88491486UL,  // ESPHome SavedNoisePsk: 32 bytes
  KEY_WIFI = 88491487UL,     // ESPHome SavedWifiSettings: ssid[33], password[65]
};

enum WifiSource : uint8_t { WIFI_NONE = 0, WIFI_SEED = 1, WIFI_FACTORY = 2, WIFI_PORTAL = 3 };

constexpr uint32_t CURRENT_SCHEMA = 1;
constexpr size_t WIFI_SIZE = 98, PSK_SIZE = 32;

// Settings carried by an image built from a local configuration: the build
// that replaces an older, credential-baked image on a unit. Empty fields are
// absent. Released images carry no seed.
struct Seed {
  std::string wifi_ssid, wifi_password, name, friendly_name, ota_password;
  uint8_t api_psk[PSK_SIZE];
  bool has_api_psk{false};
};

// Where the factory firmware kept its settings: its NVS partition.
struct FactoryNvs {
  const FlashPort *port;
  uint32_t address, size;
};

// Raises the schema to CURRENT_SCHEMA. Returns the steps applied.
int migrate(Store &store, const Seed &seed, const FactoryNvs &factory);

// Packs ssid and password into ESPHome's SavedWifiSettings layout.
bool pack_wifi(const std::string &ssid, const std::string &password, uint8_t out[WIFI_SIZE]);
bool wifi_ssid(const Store &store, std::string &ssid);

}  // namespace fp2_settings
