#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace fp2_wire {

// Generated from retained images and tied to one ESP32. No vendor images or
// device identifiers are checked into the repository.
struct LoaderInstallImage {
  const uint8_t *stage;
  size_t stage_size;
  const uint8_t *normal;
  size_t normal_size;
  std::array<uint8_t, 4> envelope_crc;
  std::array<uint8_t, 32> factory_sha;
  std::array<uint8_t, 32> candidate_sha;
  std::array<uint8_t, 32> first_stage_sha;
  size_t first_stage_size;
  std::array<uint8_t, 6> esp_mac;
};

inline constexpr size_t RADAR_ENVELOPE_CRC_OFFSET = 0x25000d;
inline constexpr size_t RADAR_BUNDLE_SIZE = RADAR_ENVELOPE_CRC_OFFSET + 4;
inline constexpr size_t RADAR_NORMAL_OFFSET = 0x12000;
inline constexpr size_t RADAR_NORMAL_END = 0xc0000;
inline constexpr size_t RADAR_UPDATE_BANK = 0x2c0000;
inline constexpr size_t RADAR_UPDATE_BANK_SIZE = 0x280000;

}  // namespace fp2_wire
