#pragma once

#include <cstddef>
#include <cstdint>

namespace fp2_wire {

// CRC-32/zlib. Start with 0; feed the result back in to continue a stream.
uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t count);

// Read-only view of a radar firmware container (format 1) held in memory, normally flash.
// The radar bank it describes is never materialised: read() produces any slice of it.
//
//   header, 32 bytes: "FP2F", u16 format, u16 segment_count, u32 firmware_version, u32 bank_size,
//                     u32 loader_offset, u32 loader_size, u32 payload_crc32 (all bytes after the
//                     header), u32 reserved (zero)
//   segments: segment_count x {u32 bank_offset, u32 data_offset, u32 length}, sorted, disjoint,
//             none inside the 16-byte bank manifest
//   data blobs
// Bank: bank_size bytes of 0xFF, 16-byte manifest {"FP2R", generation, ~generation, "FP2R"},
// every segment copied to its bank_offset.
class RadarFirmware {
 public:
  static constexpr size_t HEADER_BYTES = 32;
  static constexpr size_t SEGMENT_BYTES = 12;
  static constexpr size_t MANIFEST_BYTES = 16;
  static constexpr uint32_t BLOCK_BYTES = 512;
  static constexpr uint32_t MAX_BANK_BYTES = 0x400000;
  static constexpr uint32_t MAX_SEGMENTS = 4096;

  // Validates everything. On false the object stays unusable.
  bool open(const uint8_t *data, size_t size);
  bool valid() const { return this->data_ != nullptr; }
  uint32_t version() const { return this->version_; }
  uint32_t bank_size() const { return this->bank_size_; }
  uint32_t loader_offset() const { return this->loader_offset_; }
  uint32_t loader_size() const { return this->loader_size_; }
  size_t size() const { return this->size_; }

  // Bank bytes [bank_offset, bank_offset + count) for a release of `generation`.
  bool read(uint32_t generation, uint32_t bank_offset, uint8_t *out, size_t count) const;
  // CRC-32 of the whole expanded bank, streamed.
  uint32_t bank_crc32(uint32_t generation) const;

 private:
  uint32_t segment_(size_t index, size_t field) const;
  const uint8_t *data_{nullptr};
  size_t size_{0};
  uint32_t segments_{0};
  uint32_t version_{0};
  uint32_t bank_size_{0};
  uint32_t loader_offset_{0};
  uint32_t loader_size_{0};
};

}  // namespace fp2_wire
