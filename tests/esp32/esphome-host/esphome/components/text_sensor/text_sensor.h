#pragma once
#include <string>
namespace esphome::text_sensor { struct TextSensor { std::string state; bool known=false; bool has_state() const {return known;} void publish_state(const std::string &v) {state=v;known=true;} }; }
