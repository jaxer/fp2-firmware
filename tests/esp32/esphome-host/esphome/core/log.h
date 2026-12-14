#pragma once
#include <cstdio>
#include <string>
#include <vector>

namespace esphome {
inline std::vector<std::string> test_log_messages;
template<class... A> void test_log(const char *, const char *format, A... args) {
  char text[1024];
  if constexpr (sizeof...(args))
    std::snprintf(text, sizeof(text), format, args...);
  else
    std::snprintf(text, sizeof(text), "%s", format);
  test_log_messages.emplace_back(text);
}
template<class... A> void test_log_ignored(A...) {}
}  // namespace esphome
// Debug lines are not part of the captured host log.
#define ESP_LOGD(...) ::esphome::test_log_ignored(__VA_ARGS__)
#define ESP_LOGI(...) ::esphome::test_log(__VA_ARGS__)
#define ESP_LOGW(...) ::esphome::test_log(__VA_ARGS__)
#define ESP_LOGE(...) ::esphome::test_log(__VA_ARGS__)
#define ESP_LOGCONFIG(...) ::esphome::test_log(__VA_ARGS__)
#define LOG_SENSOR(...) ((void)0)
#define LOG_BINARY_SENSOR(...) ((void)0)
#define LOG_TEXT_SENSOR(...) ((void)0)
