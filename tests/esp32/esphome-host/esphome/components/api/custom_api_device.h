#pragma once
#include <string>
#include <map>
namespace esphome::api { class CustomAPIDevice { protected: void fire_homeassistant_event(const std::string &,const std::map<std::string,std::string> &) {} }; }
