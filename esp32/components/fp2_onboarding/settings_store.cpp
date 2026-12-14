#include "settings_store.h"

#include <cstring>

namespace fp2_settings {
namespace {

uint32_t le32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | static_cast<uint32_t>(p[3]) << 24; }

void put32(uint8_t *p, uint32_t value) {
  for (int i = 0; i < 4; i++)
    p[i] = value >> (8 * i);
}

bool valid_entries(const uint8_t *data, size_t length) {
  size_t offset = 0;
  while (offset < length) {
    if (length - offset < 5 || length - offset - 5 < data[offset + 4])
      return false;
    offset += 5 + data[offset + 4];
  }
  return true;
}

}  // namespace

uint32_t crc32(const uint8_t *data, size_t size, uint32_t crc) {
  crc = ~crc;
  for (size_t i = 0; i < size; i++) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; bit++)
      crc = crc & 1 ? (crc >> 1) ^ 0xEDB88320u : crc >> 1;
  }
  return ~crc;
}

void Store::load(const FlashPort &port) {
  this->entries_.clear();
  this->sequence_ = this->schema_ = 0;
  this->slot_ = -1;
  this->dirty_ = false;
  static uint8_t sector[SECTOR];
  for (int slot = 0; slot < 2; slot++) {
    if (!port.read(port.context, this->base_ + slot * SECTOR, sector, SECTOR))
      continue;
    uint32_t length = le32(sector + 12);
    if (le32(sector) != MAGIC || length > CAPACITY ||
        crc32(sector, HEADER + length) != le32(sector + HEADER + length) ||
        !valid_entries(sector + HEADER, length))
      continue;
    uint32_t sequence = le32(sector + 4);
    // Wrapping comparison: the newer of two copies differs by one.
    if (this->slot_ >= 0 && static_cast<int32_t>(sequence - this->sequence_) <= 0)
      continue;
    this->slot_ = slot;
    this->sequence_ = sequence;
    this->schema_ = le32(sector + 8);
    this->entries_.assign(sector + HEADER, sector + HEADER + length);
  }
}

bool Store::find_(uint32_t key, size_t &offset, size_t &size) const {
  for (size_t at = 0; at + 5 <= this->entries_.size(); at += 5 + this->entries_[at + 4]) {
    if (le32(&this->entries_[at]) == key) {
      offset = at;
      size = this->entries_[at + 4];
      return true;
    }
  }
  return false;
}

bool Store::get(uint32_t key, uint8_t *data, size_t size) const {
  size_t offset, stored;
  if (!this->find_(key, offset, stored) || stored != size)
    return false;
  std::memcpy(data, &this->entries_[offset + 5], size);
  return true;
}

bool Store::get_any(uint32_t key, uint8_t *data, size_t capacity, size_t &size) const {
  size_t offset;
  if (!this->find_(key, offset, size) || size > capacity)
    return false;
  std::memcpy(data, &this->entries_[offset + 5], size);
  return true;
}

bool Store::has(uint32_t key) const {
  size_t offset, size;
  return this->find_(key, offset, size);
}

bool Store::erase(uint32_t key) {
  size_t offset, size;
  if (!this->find_(key, offset, size))
    return false;
  this->entries_.erase(this->entries_.begin() + offset, this->entries_.begin() + offset + 5 + size);
  this->dirty_ = true;
  return true;
}

bool Store::put(uint32_t key, const uint8_t *data, size_t size) {
  if (size > MAX_VALUE)
    return false;
  size_t offset, stored;
  if (this->find_(key, offset, stored)) {
    if (stored == size && std::memcmp(&this->entries_[offset + 5], data, size) == 0)
      return true;
    if (this->entries_.size() - stored + size > CAPACITY)
      return false;
    this->erase(key);
  } else if (this->entries_.size() + 5 + size > CAPACITY) {
    return false;
  }
  uint8_t head[5];
  put32(head, key);
  head[4] = size;
  this->entries_.insert(this->entries_.end(), head, head + 5);
  this->entries_.insert(this->entries_.end(), data, data + size);
  this->dirty_ = true;
  return true;
}

void Store::set_schema(uint32_t schema) {
  if (schema != this->schema_) {
    this->schema_ = schema;
    this->dirty_ = true;
  }
}

bool Store::commit(const FlashPort &port) {
  if (!this->dirty_)
    return true;
  static uint8_t sector[SECTOR];
  static uint8_t check[SECTOR];
  std::memset(sector, 0xff, SECTOR);
  uint32_t sequence = this->sequence_ + 1;
  uint32_t length = this->entries_.size();
  put32(sector, MAGIC);
  put32(sector + 4, sequence);
  put32(sector + 8, this->schema_);
  put32(sector + 12, length);
  if (length)
    std::memcpy(sector + HEADER, this->entries_.data(), length);
  put32(sector + HEADER + length, crc32(sector, HEADER + length));
  int slot = this->slot_ == 0 ? 1 : 0;
  uint32_t address = this->base_ + slot * SECTOR;
  size_t written = (HEADER + length + TRAILER + 3) & ~size_t{3};
  if (!port.erase_sector(port.context, address) || !port.write(port.context, address, sector, written) ||
      !port.read(port.context, address, check, written) || std::memcmp(sector, check, written) != 0)
    return false;
  this->slot_ = slot;
  this->sequence_ = sequence;
  this->dirty_ = false;
  return true;
}

// ESP-IDF NVS format: 4 KiB pages, a 32-byte header, a 32-byte entry-state
// bitmap and 126 entries of 32 bytes. Namespaces are u8 entries in namespace 0;
// strings (0x21) and legacy blobs (0x41) follow their header entry; blobs in
// version 2 are an index (0x48) plus data chunks (0x42).
bool read_nvs_value(const FlashPort &port, uint32_t address, uint32_t size, const char *name_space,
                    const char *key, std::vector<uint8_t> &out) {
  constexpr uint32_t PAGE = 4096;
  constexpr uint32_t ACTIVE = 0xfffffffe, FULL = 0xfffffffc;
  static uint8_t page[PAGE];
  int index = -1;
  uint32_t index_sequence = 0;
  auto key_matches = [](const uint8_t *entry, const char *want) {
    char name[17] = {};
    std::memcpy(name, entry + 8, 16);
    return std::strncmp(name, want, 16) == 0;
  };
  auto written = [](const uint8_t *page, int entry) { return ((page[32 + entry / 4] >> ((entry % 4) * 2)) & 3) == 2; };
  // Pass 1: namespace index.
  for (uint32_t at = 0; at + PAGE <= size; at += PAGE) {
    if (!port.read(port.context, address + at, page, PAGE))
      return false;
    uint32_t state = le32(page);
    if (state != ACTIVE && state != FULL)
      continue;
    for (int entry = 0; entry < 126; entry++) {
      const uint8_t *e = page + 64 + entry * 32;
      if (written(page, entry) && e[0] == 0 && e[1] == 0x01 && key_matches(e, name_space) &&
          (index < 0 || static_cast<int32_t>(le32(page + 4) - index_sequence) >= 0)) {
        index = e[24];
        index_sequence = le32(page + 4);
      }
    }
  }
  if (index < 0)
    return false;
  // Pass 2: newest value; blob chunks keyed by chunk index.
  std::vector<uint8_t> value, chunks[2][8];  // [version bit][chunk]
  uint32_t value_sequence = 0, blob_size = 0;
  int blob_count = -1, blob_start = 0;
  bool have_value = false, have_index = false;
  for (uint32_t at = 0; at + PAGE <= size; at += PAGE) {
    if (!port.read(port.context, address + at, page, PAGE))
      return false;
    uint32_t state = le32(page);
    if (state != ACTIVE && state != FULL)
      continue;
    uint32_t sequence = le32(page + 4);
    for (int entry = 0; entry < 126;) {
      const uint8_t *e = page + 64 + entry * 32;
      int span = e[2] ? e[2] : 1;
      if (!written(page, entry) || e[0] != index || !key_matches(e, key)) {
        entry += written(page, entry) ? span : 1;
        continue;
      }
      uint8_t type = e[1];
      uint32_t length = e[24] | e[25] << 8;
      bool newer = !have_value || static_cast<int32_t>(sequence - value_sequence) >= 0;
      if ((type == 0x21 || type == 0x41) && length <= (span - 1) * 32u && newer) {
        value.assign(e + 32, e + 32 + length);
        value_sequence = sequence;
        have_value = true;
      } else if (type == 0x42 && (e[3] & 0x7f) < 8 && length <= (span - 1) * 32u) {
        chunks[e[3] >> 7][e[3] & 0x7f].assign(e + 32, e + 32 + length);
      } else if (type == 0x48) {
        blob_size = le32(e + 24);
        blob_count = e[28];
        blob_start = e[29];
        have_index = true;
      }
      entry += span;
    }
  }
  if (have_index && blob_count > 0 && (blob_start & 0x7f) + blob_count <= 8) {
    out.clear();
    for (int chunk = blob_start & 0x7f; chunk < (blob_start & 0x7f) + blob_count; chunk++)
      out.insert(out.end(), chunks[blob_start >> 7][chunk].begin(), chunks[blob_start >> 7][chunk].end());
    if (out.size() < blob_size)
      return false;
    out.resize(blob_size);
    return true;
  }
  if (!have_value)
    return false;
  out = value;
  return true;
}

}  // namespace fp2_settings
