#include "fp2.h"
#ifdef USE_FP2_SLEEP_VITALS
#include "hex.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include <cmath>

namespace esphome::fp2 {
void FP2Component::publish_sleep_(uint32_t now, bool packet) {
  const auto hr = this->sleep_.validity(true, now), br = this->sleep_.validity(false, now);
  if (!packet && this->sleep_revision_ == this->sleep_.revision()) return;
  this->sleep_revision_ = this->sleep_.revision();
  const auto &p = this->sleep_.packet();
  using V = ::fp2_wire::SleepVitals::Validity;
  for (size_t i = 0; i < this->sleep_sensors_.size(); ++i) {
    if (this->sleep_sensors_[i] == nullptr) continue;
    float value = NAN;
    if (i == 0 && hr == V::REPORTED) value = p.bytes[3];
    if (i == 1 && br == V::REPORTED) value = p.bytes[6];
    if (i == 2 && this->sleep_.fresh(now)) value = p.bytes[5];
    if (i == 3 && this->sleep_.fresh(now)) value = p.bytes[8];
    if (i == 4 && this->sleep_.fresh(now)) value = p.bytes[11];
    if (i == 5 && this->sleep_.coarse_known() && this->sleep_.state_fresh(now)) value = this->sleep_.coarse_state();
    this->sleep_sensors_[i]->publish_state(value);
  }
  if (this->sleep_presence_) {
    if (this->sleep_.presence_known() && this->sleep_.state_fresh(now)) this->sleep_presence_->publish_state(this->sleep_.presence());
    else this->sleep_presence_->invalidate_state();
  }
  if (this->sleep_in_bed_) {
    if (this->sleep_.bed_known() && this->sleep_.state_fresh(now)) this->sleep_in_bed_->publish_state(this->sleep_.in_bed());
    else this->sleep_in_bed_->invalidate_state();
  }
  if (this->sleep_hr_status_) this->sleep_hr_status_->publish_state(::fp2_wire::SleepVitals::label(hr));
  if (this->sleep_br_status_) this->sleep_br_status_->publish_state(::fp2_wire::SleepVitals::label(br));
  ESP_LOGI("fp2", "Sleep validity: hr=%s br=%s", ::fp2_wire::SleepVitals::label(hr), ::fp2_wire::SleepVitals::label(br));
  if (packet) {
    char encoded[25]{};
    ::fp2_wire::encode_hex(p.bytes.data(), p.bytes.size(), encoded);
    ESP_LOGI("fp2", "Sleep packet: seq=%u generation=%lu rx_ms=%lu scene=%d record=%s hr=%s br=%s",
             unsigned(p.sequence), static_cast<unsigned long>(this->sleep_.generation()),
             static_cast<unsigned long>(p.received_ms), this->sleep_.scene(), encoded,
             ::fp2_wire::SleepVitals::label(hr), ::fp2_wire::SleepVitals::label(br));
  }
}
bool FP2Component::receive_sleep_(const ::fp2_wire::Frame &frame, uint32_t now) {
  if (!this->sleep_.ingest(frame, now)) return false;
  const bool packet = frame.payload[0] == fp2_attribute_high(FP2_ATTR_SLEEP_VITALS) &&
                      frame.payload[1] == fp2_attribute_low(FP2_ATTR_SLEEP_VITALS);
  this->publish_sleep_(now, packet);
  return true;
}
}  // namespace esphome::fp2
#endif
