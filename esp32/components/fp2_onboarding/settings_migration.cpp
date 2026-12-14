#include "settings_migration.h"

#include <cstring>
#include <vector>

namespace fp2_settings {
namespace {

void put_string(Store &store, uint32_t key, const std::string &value) {
  if (!value.empty() && !store.has(key))
    store.put(key, reinterpret_cast<const uint8_t *>(value.data()), value.size());
}

// The station network the factory firmware saved (ESP-IDF wifi_config_t pieces
// in namespace nvs.net80211): sta.ssid is a u32 length plus 32 bytes, sta.pswd
// 64 bytes plus a terminator.
bool factory_wifi(const FactoryNvs &factory, std::string &ssid, std::string &password) {
  if (factory.port == nullptr)
    return false;
  std::vector<uint8_t> raw_ssid, raw_password;
  if (!read_nvs_value(*factory.port, factory.address, factory.size, "nvs.net80211", "sta.ssid", raw_ssid) ||
      !read_nvs_value(*factory.port, factory.address, factory.size, "nvs.net80211", "sta.pswd", raw_password) ||
      raw_ssid.size() != 36)
    return false;
  uint32_t length = raw_ssid[0] | raw_ssid[1] << 8 | raw_ssid[2] << 16 | static_cast<uint32_t>(raw_ssid[3]) << 24;
  if (length == 0 || length > 32)
    return false;
  ssid.assign(reinterpret_cast<const char *>(&raw_ssid[4]), length);
  size_t end = 0;
  while (end < raw_password.size() && end < 64 && raw_password[end] != 0)
    end++;
  password.assign(reinterpret_cast<const char *>(raw_password.data()), end);
  return true;
}

// Schema 1: the first generic image. Takes over what an older image or the
// factory firmware left: the build seed first, then the factory Wi-Fi.
void to_schema_1(Store &store, const Seed &seed, const FactoryNvs &factory) {
  uint8_t wifi[WIFI_SIZE];
  if (!store.has(KEY_WIFI)) {
    std::string ssid, password;
    uint8_t source = WIFI_NONE;
    if (!seed.wifi_ssid.empty() && pack_wifi(seed.wifi_ssid, seed.wifi_password, wifi)) {
      source = WIFI_SEED;
    } else if (factory_wifi(factory, ssid, password) && pack_wifi(ssid, password, wifi)) {
      source = WIFI_FACTORY;
    }
    if (source != WIFI_NONE) {
      store.put(KEY_WIFI, wifi, WIFI_SIZE);
      store.put(KEY_WIFI_SOURCE, &source, 1);
    }
  }
  if (seed.has_api_psk && !store.has(KEY_API_PSK))
    store.put(KEY_API_PSK, seed.api_psk, PSK_SIZE);
  put_string(store, KEY_NAME, seed.name);
  put_string(store, KEY_FRIENDLY_NAME, seed.friendly_name);
  put_string(store, KEY_OTA_PASSWORD, seed.ota_password);
}

}  // namespace

bool pack_wifi(const std::string &ssid, const std::string &password, uint8_t out[WIFI_SIZE]) {
  if (ssid.empty() || ssid.size() > 32 || password.size() > 64)
    return false;
  std::memset(out, 0, WIFI_SIZE);
  std::memcpy(out, ssid.data(), ssid.size());
  std::memcpy(out + 33, password.data(), password.size());
  return true;
}

bool wifi_ssid(const Store &store, std::string &ssid) {
  uint8_t wifi[WIFI_SIZE];
  if (!store.get(KEY_WIFI, wifi, WIFI_SIZE))
    return false;
  ssid.assign(reinterpret_cast<const char *>(wifi), strnlen(reinterpret_cast<const char *>(wifi), 32));
  return true;
}

int migrate(Store &store, const Seed &seed, const FactoryNvs &factory) {
  int applied = 0;
  if (store.schema() < 1) {
    to_schema_1(store, seed, factory);
    store.set_schema(1);
    applied++;
  }
  // Later layouts: if (store.schema() < 2) { to_schema_2(store); store.set_schema(2); applied++; }
  return applied;
}

}  // namespace fp2_settings
