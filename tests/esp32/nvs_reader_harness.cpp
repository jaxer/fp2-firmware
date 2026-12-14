// Reads an ESP-IDF NVS partition image from stdin and reports what the reader
// and the factory Wi-Fi migration make of it.
#include <cstdio>
#include <cstring>
#include <iostream>
#include <iterator>
#include <string>
#include <vector>

#include "settings_migration.h"

using namespace fp2_settings;

namespace {
std::vector<uint8_t> image;
bool read_image(void *, uint32_t address, void *data, size_t size) {
  if (address + size > image.size())
    return false;
  std::memcpy(data, image.data() + address, size);
  return true;
}
bool no_write(void *, uint32_t, const void *, size_t) { return false; }
bool no_erase(void *, uint32_t) { return false; }

void show(const FlashPort &port, const char *name_space, const char *key) {
  std::vector<uint8_t> out;
  bool ok = read_nvs_value(port, 0, image.size(), name_space, key, out);
  std::printf("%s/%s %d %zu ", name_space, key, ok, ok ? out.size() : 0);
  for (uint8_t byte : ok ? out : std::vector<uint8_t>{})
    std::printf("%02x", byte);
  std::printf("\n");
}
}  // namespace

int main() {
  std::istreambuf_iterator<char> in(std::cin), end;
  for (; in != end; ++in)
    image.push_back(static_cast<uint8_t>(*in));
  FlashPort port{read_image, no_erase, no_write, nullptr};
  show(port, "nvs.net80211", "sta.ssid");
  show(port, "nvs.net80211", "sta.pswd");
  show(port, "nvs.net80211", "sta.missing");
  show(port, "no.such.ns", "sta.ssid");
  show(port, "other", "sta.ssid");
  show(port, "other", "big");
  show(port, "other", "text");

  Store store(0);
  // An in-memory store region for the migration result.
  static std::vector<uint8_t> region(2 * Store::SECTOR, 0xff);
  FlashPort region_port{
      [](void *, uint32_t a, void *d, size_t n) { std::memcpy(d, region.data() + a, n); return true; },
      [](void *, uint32_t a) { std::memset(region.data() + a, 0xff, Store::SECTOR); return true; },
      [](void *, uint32_t a, const void *d, size_t n) { std::memcpy(region.data() + a, d, n); return true; },
      nullptr};
  store.load(region_port);
  FactoryNvs factory{&port, 0, static_cast<uint32_t>(image.size())};
  int applied = migrate(store, Seed{}, factory);
  std::string ssid;
  bool have = wifi_ssid(store, ssid);
  uint8_t wifi[WIFI_SIZE] = {};
  store.get(KEY_WIFI, wifi, WIFI_SIZE);
  std::printf("migrate %d %d %s %s\n", applied, have, ssid.c_str(), reinterpret_cast<char *>(wifi + 33));
  return 0;
}
