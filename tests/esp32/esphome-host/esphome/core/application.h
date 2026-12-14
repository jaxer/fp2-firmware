#pragma once
#include <string>
namespace esphome { struct TestApplication { std::string get_name() const { return "host-fixture"; } void feed_wdt() {} }; inline TestApplication App; }
