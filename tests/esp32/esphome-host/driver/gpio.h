#pragma once
#include <cstdint>
constexpr int GPIO_NUM_13=13,GPIO_MODE_INPUT_OUTPUT_OD=1,GPIO_PULLUP_ENABLE=1,ESP_OK=0;
struct gpio_config_t { uint64_t pin_bit_mask=0; int mode=0,pull_up_en=0; };
inline int test_gpio_level=1;
inline int gpio_config(const gpio_config_t *) {return ESP_OK;}
inline int gpio_set_level(int,int level) {test_gpio_level=level;return ESP_OK;}
inline int gpio_get_level(int) {return test_gpio_level;}
inline int gpio_reset_pin(int) {return ESP_OK;}
