#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

// Settings of the generic image: a small key/value record in two 4 KiB flash
// sectors above the factory partition table (blank on every supported unit),
// never in the factory NVS. Commits alternate between the sectors, each copy
// carrying a sequence number and a CRC, so an interrupted write leaves the
// previous copy. The record carries a schema version that the migrations in
// settings_migration.h raise.
namespace fp2_settings {

struct FlashPort {
  bool (*read)(void *context, uint32_t address, void *data, size_t size);
  bool (*erase_sector)(void *context, uint32_t address);
  bool (*write)(void *context, uint32_t address, const void *data, size_t size);
  void *context;
};

class Store {
 public:
  static constexpr uint32_t SECTOR = 4096;
  static constexpr uint32_t MAGIC = 0x53325046;  // "FP2S" little-endian
  static constexpr size_t HEADER = 16;            // magic, sequence, schema, length
  static constexpr size_t TRAILER = 4;            // CRC-32 of header and entries
  static constexpr size_t CAPACITY = SECTOR - HEADER - TRAILER;
  static constexpr size_t MAX_VALUE = 255;

  explicit Store(uint32_t base = 0) : base_(base) {}
  // Keeps the newest valid copy; with none the store is empty at schema 0.
  void load(const FlashPort &port);
  // Copies a stored value of exactly `size` bytes.
  bool get(uint32_t key, uint8_t *data, size_t size) const;
  // Copies a stored value of up to `capacity` bytes and reports its size.
  bool get_any(uint32_t key, uint8_t *data, size_t capacity, size_t &size) const;
  bool has(uint32_t key) const;
  bool put(uint32_t key, const uint8_t *data, size_t size);
  bool erase(uint32_t key);
  uint32_t schema() const { return this->schema_; }
  void set_schema(uint32_t schema);
  bool dirty() const { return this->dirty_; }
  uint32_t sequence() const { return this->sequence_; }
  // Writes the other sector when something changed; reads it back.
  bool commit(const FlashPort &port);

 private:
  bool find_(uint32_t key, size_t &offset, size_t &size) const;
  uint32_t base_;
  std::vector<uint8_t> entries_;  // key u32 LE, size u8, value
  uint32_t sequence_{0}, schema_{0};
  int slot_{-1};
  bool dirty_{false};
};

uint32_t crc32(const uint8_t *data, size_t size, uint32_t crc = 0);

// Read-only reader of an ESP-IDF NVS partition: the newest value of a string
// or blob entry under `name_space`. Used to take over the Wi-Fi the factory
// firmware saved. False when the entry is absent or the layout is unknown.
bool read_nvs_value(const FlashPort &port, uint32_t address, uint32_t size, const char *name_space,
                    const char *key, std::vector<uint8_t> &out);

}  // namespace fp2_settings
