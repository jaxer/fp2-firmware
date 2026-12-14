#include "fp2.h"

#ifdef USE_FP2_LOADER_INSTALL
#include <algorithm>
#include <cstring>

#include "esp_mac.h"
#include "esp_partition.h"
#include "mbedtls/sha256.h"
#include "esphome/components/uart/uart_component_esp_idf.h"
#include "esphome/core/application.h"
#include "esphome/core/log.h"
#include "radar_xmodem.h"
#include "wire_frame.h"

namespace esphome::fp2 {
namespace {

using ::fp2_wire::RADAR_BUNDLE_SIZE;
using ::fp2_wire::RADAR_ENVELOPE_CRC_OFFSET;
using ::fp2_wire::RADAR_NORMAL_OFFSET;
using ::fp2_wire::RADAR_NORMAL_END;
using ::fp2_wire::RADAR_UPDATE_BANK;
using ::fp2_wire::RADAR_UPDATE_BANK_SIZE;
constexpr uint32_t RADAR_FLASH = 0xc0000000;
constexpr uint32_t RADAR_SELECTOR = RADAR_FLASH + 0x30000;
constexpr char TAG[] = "fp2.loader_install";

class Sha256 {
 public:
  Sha256() {
    mbedtls_sha256_init(&context_);
    good_ = mbedtls_sha256_starts(&context_, 0) == 0;
  }
  ~Sha256() { mbedtls_sha256_free(&context_); }
  bool update(const uint8_t *bytes, size_t count) {
    good_ = good_ && mbedtls_sha256_update(&context_, bytes, count) == 0;
    return good_;
  }
  bool matches(const std::array<uint8_t, 32> &expected) {
    std::array<uint8_t, 32> digest{};
    return good_ && mbedtls_sha256_finish(&context_, digest.data()) == 0 && digest == expected;
  }

 private:
  mbedtls_sha256_context context_{};
  bool good_{false};
};

struct LocalBundle {
  const esp_partition_t *partition;
  const ::fp2_wire::LoaderInstallImage &image;

  bool read_factory(size_t offset, uint8_t *destination, size_t size) const {
    return offset <= RADAR_BUNDLE_SIZE && size <= RADAR_BUNDLE_SIZE - offset &&
           esp_partition_read(partition, offset, destination, size) == ESP_OK;
  }
  void overlay(size_t offset, uint8_t *destination, size_t size) const {
    const auto copy_span = [&](size_t start, size_t length, const uint8_t *bytes) {
      const size_t first = std::max(offset, start);
      const size_t end = std::min(offset + size, start + length);
      if (first < end) std::memcpy(destination + first - offset, bytes + first - start, end - first);
    };
    copy_span(0, image.stage_size, image.stage);
    copy_span(RADAR_NORMAL_OFFSET, image.normal_size, image.normal);
    copy_span(RADAR_ENVELOPE_CRC_OFFSET, image.envelope_crc.size(), image.envelope_crc.data());
  }
};

bool valid_selector(const std::array<uint8_t, 62> &selector, bool *pending) {
  // Captured normal mode with factory erase disabled. The update request sets
  // bytes 1 and 5; an earlier accepted request whose reset did not happen
  // leaves exactly that state.
  constexpr std::array<uint8_t, 6> normal{0xaa, 0, 3, 0, 0, 0};
  constexpr std::array<uint8_t, 6> requested{0xaa, 1, 3, 0, 0, 1};
  const auto crc = fp2_wire_crc16(selector.data(), selector.size() - 2);
  *pending = std::equal(requested.begin(), requested.end(), selector.begin());
  return (*pending || std::equal(normal.begin(), normal.end(), selector.begin())) && selector[15] == 0x55 &&
         selector[60] == (crc >> 8) && selector[61] == (crc & 0xff);
}

}  // namespace

bool FP2Component::loader_install_available_() const {
  return this->loader_install_image_ != nullptr && this->allow_tx_ &&
         !this->radar_trial_.active() && !this->upload_active_ &&
         !this->recovery_held_ && !this->recovery_requested_ &&
         !this->configuration_read_active_ && !this->learning_busy_() &&
         this->configuration_state_ != ConfigurationState::QUEUED &&
         this->configuration_state_ != ConfigurationState::SENT;
}

bool FP2Component::prepare_loader_install() {
  if (!this->loader_install_available_() ||
      (this->loader_install_ != LoaderInstall::IDLE && this->loader_install_ != LoaderInstall::READY)) return false;
  this->loader_install_ = LoaderInstall::PREPARE;
  return true;
}

bool FP2Component::start_loader_install() {
  if (!this->loader_install_available_() || this->loader_install_ != LoaderInstall::READY ||
      millis() - this->loader_install_prepared_at_ >= 120000) return false;
  this->loader_install_ = LoaderInstall::START;
  return true;
}

void FP2Component::publish_loader_install_(const char *state) {
  ESP_LOGI(TAG, "%s", state);
  if (this->loader_install_status_ != nullptr) this->loader_install_status_->publish_state(state);
}

bool FP2Component::service_loader_install_() {
  const bool start = this->loader_install_ == LoaderInstall::START;
  if (!start && this->loader_install_ != LoaderInstall::PREPARE) return false;
  this->loader_install_ = LoaderInstall::IDLE;
  const auto &image = *this->loader_install_image_;
  const auto partition = esp_partition_find_first(ESP_PARTITION_TYPE_DATA,
      static_cast<esp_partition_subtype_t>(0xfe), "mcu_ota");
  auto &port = *static_cast<uart::IDFUARTComponent *>(this->parent_);
  std::array<uint8_t, 6> mac{};
  if (!this->loader_install_available_() || !port.is_ready() ||
      this->parent_->get_baud_rate() != 921600 ||
      esp_efuse_mac_get_default(mac.data()) != ESP_OK || mac != image.esp_mac ||
      partition == nullptr || partition->address != 0x433000 || partition->size != 0x400000 ||
      image.stage == nullptr || image.stage_size != 0xffc4 ||
      image.normal == nullptr || image.normal_size != RADAR_NORMAL_END - RADAR_NORMAL_OFFSET ||
      image.first_stage_size == 0 || image.first_stage_size > 0x30000) {
    this->publish_loader_install_("preflight_identity_rejected");
    return true;
  }

  LocalBundle bundle{partition, image};
  std::array<uint8_t, 1024> bytes{};
  Sha256 factory, candidate;
  for (size_t offset = 0; offset < RADAR_BUNDLE_SIZE; offset += bytes.size()) {
    const size_t size = std::min(bytes.size(), RADAR_BUNDLE_SIZE - offset);
    if (!bundle.read_factory(offset, bytes.data(), size) || !factory.update(bytes.data(), size)) break;
    bundle.overlay(offset, bytes.data(), size);
    if (!candidate.update(bytes.data(), size)) break;
    App.feed_wdt();
    if ((offset & 0x3fff) == 0) delay(1);
  }
  if (!factory.matches(image.factory_sha) || !candidate.matches(image.candidate_sha)) {
    this->publish_loader_install_("preflight_bundle_rejected");
    return true;
  }

  auto write = [&port](const uint8_t *data, size_t size) {
    if (port.is_failed()) return false;
    port.write_array(data, size);
    return !port.is_failed() && port.flush() == uart::UARTFlushResult::UART_FLUSH_RESULT_SUCCESS;
  };
  // Drain a bounded amount of stale data and use a separate parser while
  // owning the wire. The ESPHome application loop and its OTA server cannot
  // run another action or transmit into the critical section.
  const size_t queued = std::min(this->available(), size_t{4096});
  for (size_t i = 0; i < queued; ++i) {
    uint8_t byte;
    if (!this->read_byte(&byte)) break;
  }
  ::fp2_wire::Parser parser;
  ::fp2_wire::Frame response;
  auto receive_frame = [&](uint32_t timeout, auto accept) {
    const uint32_t started = millis();
    while (millis() - started < timeout) {
      for (size_t i = 0; i < 512 && this->available() != 0; ++i) {
        uint8_t byte;
        if (!this->read_byte(&byte)) return false;
        if (parser.feed(byte, response) && accept(response)) return true;
      }
      App.feed_wdt();
      delay(1);
    }
    return false;
  };
  auto framed_write = [&](const uint8_t *payload, size_t size) {
    uint8_t frame[FP2_WIRE_FRAME_OVERHEAD + 12];
    const size_t total = fp2_wire_encode(frame, sizeof(frame), this->query_sequence_++, 1, payload, size);
    return total && write(frame, total);
  };
  auto read_monitor = [&](uint32_t address, uint8_t *out, uint8_t count) {
    const uint8_t request[] = {1, 2, 'F', 'P', '2', 'M', 1,
        uint8_t(address >> 24), uint8_t(address >> 16), uint8_t(address >> 8), uint8_t(address), count};
    const uint8_t prefix[] = {1, 2, 5, 0, uint8_t(8 + count), 3, 'M', 0,
        request[7], request[8], request[9], request[10], count};
    // A monitor read changes nothing on the radar, and the reply repeats its
    // address and count, so an unanswered read may be asked again.
    for (int attempt = 0; attempt < 3; ++attempt) {
      if (attempt != 0) {
        ++this->loader_install_read_retries_;
        ESP_LOGW(TAG, "monitor read 0x%08x repeated (%d)", static_cast<unsigned>(address), attempt);
      }
      if (!framed_write(request, sizeof(request))) return false;
      if (receive_frame(500, [&](const auto &frame) {
            if (frame.operation != FP2_WIRE_RESPONSE || frame.payload.size() != sizeof(prefix) + count ||
                !std::equal(std::begin(prefix), std::end(prefix), frame.payload.begin())) return false;
            std::copy_n(frame.payload.begin() + sizeof(prefix), count, out);
            return true;
          })) return true;
    }
    return false;
  };
  auto verify_boot = [&]() {
    Sha256 first;
    for (size_t offset = 0; offset < image.first_stage_size; offset += 128) {
      const auto count = static_cast<uint8_t>(std::min(size_t{128}, image.first_stage_size - offset));
      if (!read_monitor(RADAR_FLASH + offset, bytes.data(), count) || !first.update(bytes.data(), count)) {
        ESP_LOGW(TAG, "preflight: first-stage read failed at offset 0x%05x", static_cast<unsigned>(offset));
        return false;
      }
    }
    const bool same = first.matches(image.first_stage_sha);
    if (!same) ESP_LOGW(TAG, "preflight: first-stage digest differs over %u bytes", static_cast<unsigned>(image.first_stage_size));
    return same;
  };
  std::array<uint8_t, 62> selector{};
  const char *rejected = nullptr;
  bool update_pending = false;
  if (!verify_boot()) rejected = "first stage";
  else if (!read_monitor(RADAR_SELECTOR, selector.data(), selector.size())) rejected = "selector read";
  else if (!valid_selector(selector, &update_pending)) rejected = "selector content";
  else if (!read_monitor(RADAR_FLASH + RADAR_UPDATE_BANK + RADAR_NORMAL_OFFSET, bytes.data(), 128)) rejected = "normal header read";
  else if (!std::equal(bytes.begin(), bytes.begin() + 128, image.normal)) rejected = "normal header content";
  if (rejected != nullptr) {
    ESP_LOGW(TAG, "preflight: rejected at %s", rejected);
    if (std::strcmp(rejected, "selector content") == 0)
      ESP_LOGW(TAG, "preflight: selector %s", format_hex(selector.data(), selector.size()).c_str());
    this->publish_loader_install_("preflight_radar_rejected");
    return true;
  }
  ESP_LOGI(TAG, "preflight: radar checks passed, %u monitor reads repeated, update request %s",
           static_cast<unsigned>(this->loader_install_read_retries_), update_pending ? "already set" : "not set");
  if (!start) {
    this->loader_install_prepared_at_ = millis();
    this->loader_install_ = LoaderInstall::READY;
    this->publish_loader_install_("prepared_no_radar_writes");
    return true;
  }

  // From the flag onwards, failure is ambiguous. Never automatically reset a
  // second time or start another transaction on this boot.
  this->loader_install_ = LoaderInstall::UNCERTAIN;
  this->publish_loader_install_("programming_locally");
  const uint8_t update[] = {1, 0x27, 4, 1};
  const uint8_t accepted[] = {1, 0x27, 0, 0};
  // 0127 is a typed write: operation 2, with tag 4 and value 1 in the payload.
  // The factory installer's frame is 55 00 01 ss 02 00 04 cc 01 27 04 01.
  uint8_t command[FP2_WIRE_FRAME_OVERHEAD + sizeof(update)];
  const size_t command_size = fp2_wire_encode(command, sizeof(command), this->query_sequence_++, 2,
                                               update, sizeof(update));
  // A request the radar already stored is not sent a second time.
  if (!update_pending &&
      (!command_size || !write(command, command_size) || !receive_frame(3000, [&](const auto &frame) {
        return frame.operation == FP2_WIRE_ACK && frame.payload.size() == sizeof(accepted) &&
               std::equal(std::begin(accepted), std::end(accepted), frame.payload.begin());
      }))) {
    this->publish_loader_install_("update_flag_unconfirmed");
    return true;
  }
  ESP_LOGI(TAG, "Radar reset request: origin=loader_install uptime_ms=%lu",
           static_cast<unsigned long>(millis()));
  if (!this->pulse_radar_reset_(true)) {
    this->publish_loader_install_("update_reset_uncertain");
    return true;
  }

  ::fp2_wire::RadarXmodem transport;
  struct Link {
    LocalBundle &bundle;
    decltype(write) &transmit;
  } link{bundle, write};
  transport.start(millis(), RADAR_BUNDLE_SIZE);
  using State = ::fp2_wire::RadarXmodem::State;
  while (transport.state() != State::COMPLETE && transport.state() != State::FAILED) {
    for (size_t i = 0; i < 512 && transport.state() != State::COMPLETE && this->available(); ++i) {
      uint8_t byte;
      if (!this->read_byte(&byte)) break;
      transport.receive(byte);
    }
    transport.poll(millis(), &link,
      [](void *ctx, size_t offset, uint8_t *out, size_t size) {
        auto &local = static_cast<Link *>(ctx)->bundle;
        if (!local.read_factory(offset, out, size)) return false;
        local.overlay(offset, out, size);
        return true;
      },
      [](void *ctx, const uint8_t *data, size_t size) { return static_cast<Link *>(ctx)->transmit(data, size); });
    App.feed_wdt();
    delay(1);
  }
  if (transport.state() != State::COMPLETE) {
    ESP_LOGW(TAG, "Unconfirmed transfer after %u acknowledged blocks", unsigned(transport.blocks_acked()));
    this->publish_loader_install_("transfer_unconfirmed");
    return true;
  }

  unsigned reports = 0;
  if (!receive_frame(15000, [&](const auto &frame) {
    const auto &p = frame.payload;
    return frame.operation == FP2_WIRE_REPORT && p.size() >= 3 && p[0] == 1 &&
           (p[1] == 2 || p[1] == 0x16 || p[1] == fp2_attribute_low(FP2_ATTR_TARGET_SNAPSHOT)) && ++reports == 2;
  })) {
    this->publish_loader_install_("transport_complete_radar_boot_unconfirmed");
    return true;
  }

  this->publish_loader_install_("radar_reporting_reading_back_update_bank");
  Sha256 written;
  const uint32_t verify_started = millis();
  for (size_t offset = 0; offset < RADAR_UPDATE_BANK_SIZE;) {
    const bool padding = offset >= RADAR_BUNDLE_SIZE;
    const size_t end = padding ? RADAR_UPDATE_BANK_SIZE : RADAR_BUNDLE_SIZE;
    const auto count = static_cast<uint8_t>(std::min(size_t{128}, end - offset));
    if (millis() - verify_started >= 240000 ||
        !read_monitor(RADAR_FLASH + RADAR_UPDATE_BANK + offset, bytes.data(), count) ||
        (padding && !std::all_of(bytes.begin(), bytes.begin() + count, [](uint8_t b) { return b == 0xff; })) ||
        (!padding && !written.update(bytes.data(), count))) {
      this->publish_loader_install_("radar_reporting_bank_readback_unconfirmed");
      return true;
    }
    offset += count;
    App.feed_wdt();
  }
  if (!written.matches(image.candidate_sha)) {
    this->publish_loader_install_("radar_reporting_bank_digest_mismatch");
    return true;
  }
  this->loader_install_ = LoaderInstall::FINISHED;
  this->publish_loader_install_("bank_verified_radar_reporting");
  return true;
}

}  // namespace esphome::fp2
#endif
