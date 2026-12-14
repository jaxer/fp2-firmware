#pragma once

#include "esphome/components/update/update_entity.h"

namespace esphome::fp2 {

class FP2Component;

// Home Assistant update entity "Radar firmware": installed = the radar's reported software version,
// latest = the container embedded in this image, install = the radar updater. State is derived by
// the component; this class only presents it.
class RadarFirmwareUpdate : public update::UpdateEntity {
 public:
  void set_parent(FP2Component *parent) { this->parent_ = parent; }
  void perform(bool force) override;
  void check() override { this->refresh(); }
  void refresh();

 protected:
  FP2Component *parent_{nullptr};
  uint32_t published_percent_{~uint32_t(0)};
  update::UpdateState published_state_{update::UPDATE_STATE_UNKNOWN};
  std::string published_current_;
};

}  // namespace esphome::fp2
