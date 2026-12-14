#pragma once
#include <cmath>
namespace esphome::sensor { struct Sensor { float state=NAN; bool known=false; bool has_state() const { return known; } void publish_state(float v) {state=v;known=true;} }; }
