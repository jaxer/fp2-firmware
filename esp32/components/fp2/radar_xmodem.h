#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace fp2_wire {

// Sender for the factory receiver. The caller owns reset and UART
// exclusivity, and presents an already verified local image through the Reader.
class RadarXmodem {
 public:
  using Read = bool (*)(void *, size_t, uint8_t *, size_t);
  using Write = bool (*)(void *, const uint8_t *, size_t);
  enum class State { IDLE, READY, SEND, ACK, EOT, EOT_ACK, COMPLETE, FAILED };
  void start(uint32_t now, size_t length);
  void receive(uint8_t byte);
  void poll(uint32_t now, void *context, Read read, Write write);
  State state() const { return state_; }
  size_t blocks_acked() const { return block_; }

 private:
  static constexpr size_t BLOCK = 1024;
  static constexpr uint32_t ACK_TIMEOUT = 3000;
  State state_{State::IDLE};
  size_t length_{0}, block_{0};
  uint32_t started_{0}, sent_{0};
  unsigned attempts_{0};
  std::array<uint8_t, BLOCK + 5> packet_{};
};

}  // namespace fp2_wire
