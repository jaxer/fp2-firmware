#include "radar_xmodem.h"

#include <algorithm>

namespace fp2_wire {

void RadarXmodem::start(uint32_t now, size_t length) {
  state_ = length ? State::READY : State::FAILED;
  length_ = length;
  started_ = now;
  block_ = attempts_ = 0;
}

void RadarXmodem::receive(uint8_t byte) {
  switch (state_) {
    case State::READY:
      if (byte == 'C') state_ = State::SEND;
      else if (byte != 0xff && byte != 0x00) state_ = State::FAILED;
      break;
    case State::ACK:
      if (byte == 0x06) {
        ++block_;
        attempts_ = 0;
        state_ = block_ * BLOCK >= length_ ? State::EOT : State::SEND;
      } else if (byte == 0x15) {
        state_ = State::SEND;
      } else if (!(byte == 'C' && block_ == 0)) {
        state_ = State::FAILED;
      }
      break;
    case State::EOT_ACK:
      if (byte == 0x06) state_ = State::COMPLETE;
      else if (byte == 0x15) state_ = State::EOT;
      else state_ = State::FAILED;
      break;
    case State::SEND:
    case State::EOT:
      if (byte == 0x18) state_ = State::FAILED;
      break;
    default:
      break;
  }
}

void RadarXmodem::poll(uint32_t now, void *context, Read read, Write write) {
  if (state_ == State::IDLE || state_ == State::FAILED || state_ == State::COMPLETE) return;
  if (now - started_ >= 900000 || (state_ == State::READY && now - started_ >= 20000)) {
    state_ = State::FAILED;
    return;
  }
  if (now - sent_ >= ACK_TIMEOUT) {
    if (state_ == State::ACK) state_ = State::SEND;
    if (state_ == State::EOT_ACK) state_ = State::EOT;
  }
  if (state_ == State::EOT) {
    const uint8_t eot = 0x04;
    state_ = ++attempts_ <= 4 && write(context, &eot, 1) ? State::EOT_ACK : State::FAILED;
    sent_ = now;
    return;
  }
  if (state_ != State::SEND) return;

  if (++attempts_ > 5) {
    state_ = State::FAILED;
    return;
  }
  const size_t offset = block_ * BLOCK;
  const size_t length = std::min(length_ - offset, BLOCK);
  packet_.fill(0xff);
  if (!read(context, offset, packet_.data() + 3, length)) {
    state_ = State::FAILED;
    return;
  }
  packet_[0] = 2;
  packet_[1] = static_cast<uint8_t>(block_ + 1);
  packet_[2] = static_cast<uint8_t>(~packet_[1]);
  uint16_t crc = 0;
  for (size_t i = 3; i < 3 + BLOCK; ++i) {
    crc ^= uint16_t(packet_[i]) << 8;
    for (unsigned bit = 0; bit < 8; ++bit)
      crc = static_cast<uint16_t>((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
  }
  packet_[3 + BLOCK] = static_cast<uint8_t>(crc >> 8);
  packet_[4 + BLOCK] = static_cast<uint8_t>(crc);
  state_ = write(context, packet_.data(), packet_.size()) ? State::ACK : State::FAILED;
  sent_ = now;
}

}  // namespace fp2_wire
