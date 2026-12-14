// Settings store, migrations and the factory-NVS reader against in-memory flash.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "settings_migration.h"

using namespace fp2_settings;

#define CHECK(condition)                                                    \
  do {                                                                      \
    if (!(condition)) {                                                     \
      std::fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #condition);  \
      std::exit(1);                                                         \
    }                                                                       \
  } while (0)

namespace {

constexpr uint32_t BASE = 0x1000;

struct Flash {
  std::vector<uint8_t> bytes = std::vector<uint8_t>(BASE + 2 * Store::SECTOR, 0xff);
  int fail_write = 0;  // fail the Nth following write (1 = next); the sector is half written
  int erases = 0;
  std::vector<uint32_t> erased;
};

bool flash_read(void *c, uint32_t address, void *data, size_t size) {
  auto *f = static_cast<Flash *>(c);
  if (address + size > f->bytes.size())
    return false;
  std::memcpy(data, &f->bytes[address], size);
  return true;
}
bool flash_erase(void *c, uint32_t address) {
  auto *f = static_cast<Flash *>(c);
  f->erases++;
  f->erased.push_back(address);
  std::memset(&f->bytes[address], 0xff, Store::SECTOR);
  return true;
}
bool flash_write(void *c, uint32_t address, const void *data, size_t size) {
  auto *f = static_cast<Flash *>(c);
  if (f->fail_write && --f->fail_write == 0) {
    std::memcpy(&f->bytes[address], data, size / 2);
    return false;
  }
  std::memcpy(&f->bytes[address], data, size);
  return true;
}

FlashPort port_of(Flash &flash) { return FlashPort{flash_read, flash_erase, flash_write, &flash}; }

std::vector<uint8_t> bytes(const char *text) { return std::vector<uint8_t>(text, text + std::strlen(text)); }

bool put(Store &s, uint32_t key, const char *text) {
  auto v = bytes(text);
  return s.put(key, v.data(), v.size());
}
std::string get(const Store &s, uint32_t key) {
  uint8_t data[Store::MAX_VALUE];
  size_t size = 0;
  if (!s.get_any(key, data, sizeof data, size))
    return "<none>";
  return std::string(reinterpret_cast<char *>(data), size);
}

void rewrite_crc(Flash &f, int slot) {
  uint8_t *sector = &f.bytes[BASE + slot * Store::SECTOR];
  uint32_t length = sector[12] | sector[13] << 8 | sector[14] << 16 | static_cast<uint32_t>(sector[15]) << 24;
  uint32_t crc = crc32(sector, Store::HEADER + length);
  for (int i = 0; i < 4; i++)
    sector[Store::HEADER + length + i] = crc >> (8 * i);
}

void set_sequence(Flash &f, int slot, uint32_t sequence) {
  uint8_t *sector = &f.bytes[BASE + slot * Store::SECTOR];
  for (int i = 0; i < 4; i++)
    sector[4 + i] = sequence >> (8 * i);
  rewrite_crc(f, slot);
}

void test_empty_and_round_trip() {
  Flash flash;
  auto port = port_of(flash);
  Store s(BASE);
  s.load(port);
  CHECK(s.schema() == 0 && s.sequence() == 0 && !s.dirty());
  CHECK(!s.has(1) && get(s, 1) == "<none>");
  CHECK(s.commit(port) && flash.erases == 0);  // nothing changed, nothing written

  CHECK(put(s, 1, "node") && put(s, 2, "Friendly Name"));
  uint8_t raw[4] = {1, 2, 3, 4};
  CHECK(s.put(88491486UL, raw, 4));
  s.set_schema(7);
  CHECK(s.dirty() && s.commit(port) && !s.dirty() && s.sequence() == 1);

  Store r(BASE);
  r.load(port);
  CHECK(r.schema() == 7 && r.sequence() == 1);
  CHECK(get(r, 1) == "node" && get(r, 2) == "Friendly Name");
  uint8_t back[4];
  CHECK(r.get(88491486UL, back, 4) && std::memcmp(back, raw, 4) == 0);
  CHECK(!r.get(88491486UL, back, 3));  // exact size only
  uint8_t small[2];
  size_t size = 0;
  CHECK(!r.get_any(2, small, 2, size));  // too small a buffer
  // Putting the same value again is not a change.
  CHECK(put(r, 1, "node") && !r.dirty());
  CHECK(put(r, 1, "other") && r.dirty() && get(r, 1) == "other");
}

void test_alternating_commits() {
  Flash flash;
  auto port = port_of(flash);
  Store s(BASE);
  s.load(port);
  put(s, 1, "a");
  CHECK(s.commit(port));
  CHECK(flash.erased.back() == BASE);
  put(s, 1, "b");
  CHECK(s.commit(port));
  CHECK(flash.erased.back() == BASE + Store::SECTOR);
  put(s, 1, "c");
  CHECK(s.commit(port));
  CHECK(flash.erased.back() == BASE);
  Store r(BASE);
  r.load(port);
  CHECK(get(r, 1) == "c" && r.sequence() == 3);
  // After a reload the next commit goes to the other sector than the one loaded.
  put(r, 1, "d");
  CHECK(r.commit(port) && flash.erased.back() == BASE + Store::SECTOR);
  Store r2(BASE);
  r2.load(port);
  CHECK(get(r2, 1) == "d" && r2.sequence() == 4);
}

void test_corrupted_newest_falls_back() {
  Flash flash;
  auto port = port_of(flash);
  Store s(BASE);
  s.load(port);
  put(s, 1, "old");
  CHECK(s.commit(port));
  put(s, 1, "new");
  CHECK(s.commit(port));
  flash.bytes[BASE + Store::SECTOR + Store::HEADER + 6] ^= 0x40;  // newest is slot 1
  Store r(BASE);
  r.load(port);
  CHECK(get(r, 1) == "old" && r.sequence() == 1);
  // Corrupt the older one as well: empty store.
  flash.bytes[BASE + Store::HEADER + 6] ^= 0x40;
  Store e(BASE);
  e.load(port);
  CHECK(e.sequence() == 0 && e.schema() == 0 && !e.has(1));
}

void test_failed_commit_keeps_previous() {
  Flash flash;
  auto port = port_of(flash);
  Store s(BASE);
  s.load(port);
  put(s, 1, "good");
  CHECK(s.commit(port));
  put(s, 1, "lost");
  flash.fail_write = 1;
  CHECK(!s.commit(port));
  CHECK(s.dirty() && s.sequence() == 1);
  Store r(BASE);
  r.load(port);
  CHECK(get(r, 1) == "good" && r.sequence() == 1);
  // The store retries into the same other sector and succeeds.
  CHECK(s.commit(port));
  Store r2(BASE);
  r2.load(port);
  CHECK(get(r2, 1) == "lost" && r2.sequence() == 2);
  // A write that silently stores wrong data is caught by the read-back.
  put(s, 1, "x");
  flash.bytes[BASE] = flash.bytes[BASE];  // no-op; wrong-data case below
  struct Corrupting {
    Flash *f;
  };
  FlashPort bad = port;
  bad.write = [](void *c, uint32_t address, const void *data, size_t size) {
    auto *f = static_cast<Flash *>(c);
    std::memcpy(&f->bytes[address], data, size);
    f->bytes[address + 20] ^= 1;
    return true;
  };
  CHECK(!s.commit(bad) && s.dirty());
  Store r3(BASE);
  r3.load(port);
  CHECK(get(r3, 1) == "lost");
}

void test_wrapping_sequence() {
  Flash flash;
  auto port = port_of(flash);
  Store s(BASE);
  s.load(port);
  put(s, 1, "first");
  s.commit(port);
  put(s, 1, "second");
  s.commit(port);
  // slot 0 holds "first" (1), slot 1 "second" (2): set to 0xFFFFFFFF and 0.
  set_sequence(flash, 0, 0xFFFFFFFFu);
  set_sequence(flash, 1, 0);
  Store r(BASE);
  r.load(port);
  CHECK(get(r, 1) == "second" && r.sequence() == 0);
  // Swapped: the older one has the numerically higher sequence.
  set_sequence(flash, 0, 0);
  set_sequence(flash, 1, 0xFFFFFFFFu);
  Store r2(BASE);
  r2.load(port);
  CHECK(get(r2, 1) == "first" && r2.sequence() == 0);
  // A commit after the wrap continues from the loaded sequence.
  put(r2, 1, "third");
  CHECK(r2.commit(port) && r2.sequence() == 1);
  Store r3(BASE);
  r3.load(port);
  CHECK(get(r3, 1) == "third");
}

void test_capacity() {
  Flash flash;
  auto port = port_of(flash);
  Store s(BASE);
  s.load(port);
  std::vector<uint8_t> big(Store::MAX_VALUE, 0x5a);
  CHECK(!s.put(1, big.data(), Store::MAX_VALUE + 1));
  size_t used = 0;
  uint32_t key = 100;
  while (used + 5 + Store::MAX_VALUE <= Store::CAPACITY) {
    CHECK(s.put(key++, big.data(), big.size()));
    used += 5 + big.size();
  }
  CHECK(!s.put(key, big.data(), big.size()));  // no room for another
  size_t room = Store::CAPACITY - used;
  CHECK(room >= 5);  // a smaller entry fits exactly
  CHECK(s.put(key, big.data(), room - 5));
  CHECK(!s.put(key + 1, big.data(), 0));  // 5 more bytes do not fit
  CHECK(s.put(100, big.data(), 0));  // shrinking an existing entry works
  CHECK(s.commit(port));
  Store r(BASE);
  r.load(port);
  CHECK(r.has(100) && r.has(key) && !r.has(key + 1));
  // Growing an entry beyond capacity fails and leaves it unchanged. Key 100
  // was emptied above, so refill the store to the brim first.
  uint8_t value[Store::MAX_VALUE];
  size_t size = 0;
  Store full(BASE);
  full.load(port);
  CHECK(full.put(100, big.data(), Store::MAX_VALUE));  // back to the brim
  CHECK(!full.put(key, big.data(), room - 4));
  CHECK(full.get_any(key, value, sizeof value, size) && size == room - 5);
}

void test_erase() {
  Flash flash;
  auto port = port_of(flash);
  Store s(BASE);
  s.load(port);
  put(s, 1, "a");
  put(s, 2, "b");
  put(s, 3, "c");
  CHECK(s.commit(port));
  CHECK(!s.erase(9) && !s.dirty());
  CHECK(s.erase(2) && s.dirty());
  CHECK(s.commit(port));
  Store r(BASE);
  r.load(port);
  CHECK(get(r, 1) == "a" && get(r, 2) == "<none>" && get(r, 3) == "c");
}

void test_pack_wifi() {
  uint8_t out[WIFI_SIZE];
  std::memset(out, 0xee, sizeof out);
  CHECK(pack_wifi("net", "secret", out));
  CHECK(WIFI_SIZE == 98 && std::memcmp(out, "net", 4) == 0 && out[32] == 0);
  CHECK(std::memcmp(out + 33, "secret", 7) == 0);
  for (size_t i = 40; i < WIFI_SIZE; i++)
    CHECK(out[i] == 0);
  CHECK(pack_wifi(std::string(32, 's'), std::string(64, 'p'), out));
  CHECK(out[31] == 's' && out[32] == 0 && out[33] == 'p' && out[96] == 'p' && out[97] == 0);
  CHECK(!pack_wifi("", "x", out) && !pack_wifi(std::string(33, 's'), "", out) && !pack_wifi("a", std::string(65, 'p'), out));
  CHECK(pack_wifi("open", "", out) && out[33] == 0);
}

// Factory NVS image with the Wi-Fi record, built by hand: namespace entry plus
// two legacy (version 1) blobs. The generated-image test covers version 2.
struct Seeded {
  Flash flash;
  FlashPort port;
  FactoryNvs factory;
  Seeded(bool with_factory) : port(port_of(flash)) {
    factory = FactoryNvs{with_factory ? &port : nullptr, 0, 0};
  }
};

uint8_t g_nvs[3 * 4096];
bool nvs_read(void *, uint32_t address, void *data, size_t size) {
  if (address + size > sizeof g_nvs)
    return false;
  std::memcpy(data, g_nvs + address, size);
  return true;
}
bool nvs_none(void *, uint32_t, const void *, size_t) { return false; }
bool nvs_none_erase(void *, uint32_t) { return false; }

void set_state(uint8_t *page, int entry, int state) {
  page[32 + entry / 4] = (page[32 + entry / 4] & ~(3 << ((entry % 4) * 2))) | (state << ((entry % 4) * 2));
}

// Hand-built legacy page: namespace "nvs.net80211" is index 1; blobs v1 (0x41).
void build_legacy_nvs(const char *ssid, const char *password) {
  std::memset(g_nvs, 0xff, sizeof g_nvs);
  uint8_t *page = g_nvs;
  uint32_t state = 0xfffffffe;
  std::memcpy(page, &state, 4);
  uint32_t seq = 0;
  std::memcpy(page + 4, &seq, 4);
  int entry = 0;
  auto header = [&](uint8_t ns, uint8_t type, uint8_t span, const char *key) {
    uint8_t *e = page + 64 + entry * 32;
    std::memset(e, 0xff, 32);
    e[0] = ns;
    e[1] = type;
    e[2] = span;
    e[3] = 0xff;
    std::memset(e + 8, 0, 16);
    std::strncpy(reinterpret_cast<char *>(e + 8), key, 15);
    set_state(page, entry, 2);
    return e;
  };
  uint8_t *e = header(0, 0x01, 1, "nvs.net80211");
  e[24] = 1;
  entry++;
  uint8_t blob[36] = {};
  blob[0] = std::strlen(ssid);
  std::memcpy(blob + 4, ssid, std::strlen(ssid));
  e = header(1, 0x41, 3, "sta.ssid");
  e[24] = 36;
  e[25] = 0;
  std::memcpy(page + 64 + (entry + 1) * 32, blob, 36);
  set_state(page, entry + 1, 2);
  set_state(page, entry + 2, 2);
  entry += 3;
  uint8_t pw[65] = {};
  std::memcpy(pw, password, std::strlen(password));
  e = header(1, 0x41, 4, "sta.pswd");
  e[24] = 65;
  e[25] = 0;
  std::memcpy(page + 64 + (entry + 1) * 32, pw, 65);
  for (int i = 1; i <= 3; i++)
    set_state(page, entry + i, 2);
}

void test_migration() {
  // Seed fills absent keys only; seed Wi-Fi wins over the factory Wi-Fi.
  build_legacy_nvs("factory-ssid", "factory-pass");
  FlashPort nvs{nvs_read, nvs_none_erase, nvs_none, nullptr};
  FactoryNvs factory{&nvs, 0, sizeof g_nvs};

  Flash flash;
  auto port = port_of(flash);
  Store s(BASE);
  s.load(port);
  put(s, KEY_NAME, "kept-name");  // already stored: the seed must not override it
  Seed seed;
  seed.wifi_ssid = "test-ssid";
  seed.wifi_password = "test-password";
  seed.name = "seed-name";
  seed.friendly_name = "Seed Friendly";
  seed.ota_password = "seed-ota";
  for (int i = 0; i < 32; i++)
    seed.api_psk[i] = i;
  seed.has_api_psk = true;
  CHECK(migrate(s, seed, factory) == 1);
  CHECK(s.schema() == CURRENT_SCHEMA);
  std::string ssid;
  CHECK(wifi_ssid(s, ssid) && ssid == "test-ssid");
  uint8_t source = 0xff;
  CHECK(s.get(KEY_WIFI_SOURCE, &source, 1) && source == WIFI_SEED);
  uint8_t wifi[WIFI_SIZE];
  CHECK(s.get(KEY_WIFI, wifi, WIFI_SIZE) && std::strcmp(reinterpret_cast<char *>(wifi + 33), "test-password") == 0);
  CHECK(get(s, KEY_NAME) == "kept-name" && get(s, KEY_FRIENDLY_NAME) == "Seed Friendly" &&
        get(s, KEY_OTA_PASSWORD) == "seed-ota");
  uint8_t psk[PSK_SIZE];
  CHECK(s.get(KEY_API_PSK, psk, PSK_SIZE) && psk[31] == 31);
  CHECK(s.commit(port));
  // A second run applies nothing, even with a different seed.
  Seed other;
  other.wifi_ssid = "other";
  other.name = "other-name";
  Store r(BASE);
  r.load(port);
  CHECK(r.schema() == 1 && migrate(r, other, factory) == 0 && !r.dirty());
  CHECK(wifi_ssid(r, ssid) && ssid == "test-ssid" && get(r, KEY_NAME) == "kept-name");

  // No seed: the factory Wi-Fi.
  Flash flash2;
  auto port2 = port_of(flash2);
  Store f(BASE);
  f.load(port2);
  CHECK(migrate(f, Seed{}, factory) == 1 && f.schema() == 1);
  CHECK(wifi_ssid(f, ssid) && ssid == "factory-ssid");
  CHECK(f.get(KEY_WIFI, wifi, WIFI_SIZE) && std::strcmp(reinterpret_cast<char *>(wifi + 33), "factory-pass") == 0);
  CHECK(f.get(KEY_WIFI_SOURCE, &source, 1) && source == WIFI_FACTORY);
  CHECK(!f.has(KEY_NAME) && !f.has(KEY_API_PSK));
  CHECK(migrate(f, Seed{}, factory) == 0);

  // Nothing anywhere: schema still moves to 1, no Wi-Fi.
  Flash flash3;
  Store n(BASE);
  n.load(port_of(flash3));
  CHECK(migrate(n, Seed{}, FactoryNvs{nullptr, 0, 0}) == 1 && n.schema() == 1 && !n.has(KEY_WIFI));
  // A store that already has Wi-Fi keeps it over both sources.
  Store k(BASE);
  k.load(port_of(flash3));
  uint8_t existing[WIFI_SIZE] = {'x'};
  k.put(KEY_WIFI, existing, WIFI_SIZE);
  CHECK(migrate(k, seed, factory) == 1 && wifi_ssid(k, ssid) && ssid == "x" && !k.has(KEY_WIFI_SOURCE));
}

}  // namespace

int main() {
  test_empty_and_round_trip();
  test_alternating_commits();
  test_corrupted_newest_falls_back();
  test_failed_commit_keeps_previous();
  test_wrapping_sequence();
  test_capacity();
  test_erase();
  test_pack_wifi();
  test_migration();
  std::puts("checks passed");
  return 0;
}
