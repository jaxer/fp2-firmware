#include "radar_firmware.h"

#include <cstring>

namespace fp2_wire {
namespace {

struct CrcTable {
  uint32_t value[256];
  constexpr CrcTable() : value() {
    for (uint32_t i = 0; i < 256; ++i) {
      uint32_t crc = i;
      for (int bit = 0; bit < 8; ++bit) crc = (crc >> 1) ^ ((crc & 1) ? 0xEDB88320u : 0u);
      this->value[i] = crc;
    }
  }
};
constexpr CrcTable CRC_TABLE{};

uint32_t word(const uint8_t *p) {
  return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
}
uint32_t half(const uint8_t *p) { return uint32_t(p[0]) | uint32_t(p[1]) << 8; }
void put(uint8_t *p, uint32_t v) {
  for (int i = 0; i < 4; ++i) p[i] = uint8_t(v >> (8 * i));
}
constexpr uint32_t BANK_MAGIC = 0x52325046;  // "FP2R"

}  // namespace

uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t count) {
  crc = ~crc;
  for (size_t i = 0; i < count; ++i) crc = CRC_TABLE.value[(crc ^ data[i]) & 0xFF] ^ (crc >> 8);
  return ~crc;
}

uint32_t RadarFirmware::segment_(size_t index, size_t field) const {
  return word(this->data_ + HEADER_BYTES + index * SEGMENT_BYTES + field * 4);
}

bool RadarFirmware::open(const uint8_t *data, size_t size) {
  this->data_ = nullptr;
  if (data == nullptr || size < HEADER_BYTES || std::memcmp(data, "FP2F", 4) != 0 ||
      half(data + 4) != 1)
    return false;
  const uint32_t count = half(data + 6);
  const uint32_t version = word(data + 8), bank = word(data + 12);
  const uint32_t loader_offset = word(data + 16), loader_size = word(data + 20);
  if (count == 0 || count > MAX_SEGMENTS || bank < BLOCK_BYTES || bank > MAX_BANK_BYTES ||
      bank % BLOCK_BYTES != 0 || word(data + 28) != 0 ||
      HEADER_BYTES + size_t(count) * SEGMENT_BYTES > size ||
      loader_offset > size || loader_size > size - loader_offset)
    return false;
  if (crc32_update(0, data + HEADER_BYTES, size - HEADER_BYTES) != word(data + 24)) return false;
  const size_t blobs = HEADER_BYTES + size_t(count) * SEGMENT_BYTES;
  uint32_t end = MANIFEST_BYTES;  // first free bank byte
  for (uint32_t i = 0; i < count; ++i) {
    const uint8_t *entry = data + HEADER_BYTES + size_t(i) * SEGMENT_BYTES;
    const uint32_t bank_offset = word(entry), data_offset = word(entry + 4), length = word(entry + 8);
    if (length == 0 || bank_offset < end || bank_offset > bank || length > bank - bank_offset ||
        data_offset < blobs || data_offset > size || length > size - data_offset)
      return false;
    end = bank_offset + length;
  }
  this->data_ = data;
  this->size_ = size;
  this->segments_ = count;
  this->version_ = version;
  this->bank_size_ = bank;
  this->loader_offset_ = loader_offset;
  this->loader_size_ = loader_size;
  return true;
}

bool RadarFirmware::read(uint32_t generation, uint32_t bank_offset, uint8_t *out, size_t count) const {
  if (!this->valid() || bank_offset > this->bank_size_ || count > this->bank_size_ - bank_offset) return false;
  std::memset(out, 0xFF, count);
  const uint32_t stop = bank_offset + uint32_t(count);
  if (bank_offset < MANIFEST_BYTES) {
    uint8_t manifest[MANIFEST_BYTES];
    put(manifest, BANK_MAGIC);
    put(manifest + 4, generation);
    put(manifest + 8, ~generation);
    put(manifest + 12, BANK_MAGIC);
    const uint32_t last = stop < MANIFEST_BYTES ? stop : MANIFEST_BYTES;
    std::memcpy(out, manifest + bank_offset, last - bank_offset);
  }
  // First segment whose end lies beyond bank_offset (segments are sorted and disjoint).
  uint32_t low = 0, high = this->segments_;
  while (low < high) {
    const uint32_t mid = low + (high - low) / 2;
    if (this->segment_(mid, 0) + this->segment_(mid, 2) <= bank_offset)
      low = mid + 1;
    else
      high = mid;
  }
  for (uint32_t i = low; i < this->segments_; ++i) {
    const uint32_t start = this->segment_(i, 0), length = this->segment_(i, 2);
    if (start >= stop) break;
    const uint32_t from = start > bank_offset ? start : bank_offset;
    const uint32_t to = start + length < stop ? start + length : stop;
    std::memcpy(out + (from - bank_offset), this->data_ + this->segment_(i, 1) + (from - start), to - from);
  }
  return true;
}

uint32_t RadarFirmware::bank_crc32(uint32_t generation) const {
  uint8_t chunk[BLOCK_BYTES];
  uint32_t crc = 0;
  for (uint32_t offset = 0; offset < this->bank_size_; offset += BLOCK_BYTES) {
    this->read(generation, offset, chunk, sizeof(chunk));
    crc = crc32_update(crc, chunk, sizeof(chunk));
  }
  return crc;
}

}  // namespace fp2_wire
