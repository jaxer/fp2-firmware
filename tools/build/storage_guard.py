"""PlatformIO pre-build guard: replace the generated, pinned ESP32 preferences so nothing reaches the factory NVS."""

from pathlib import Path
import hashlib

ORIGINAL_SHA256 = "c9e26028ac205ad0ea9fe62fa3d89789b6ccfc01ac098d2270fa1032c544f9b3"
STUB = """// FP2 firmware: preferences never touch the factory NVS. Wi-Fi and the API key
// persist in the onboarding settings store (fp2_onboarding); the rest is nonpersistent.
#include "esphome/core/preferences.h"
#ifdef USE_ESP32
namespace fp2_settings {
bool preference_load(uint32_t key, uint8_t *data, size_t size);
bool preference_save(uint32_t key, const uint8_t *data, size_t size);
bool preference_sync();
}
namespace esphome::esp32 {
bool ESP32PreferenceBackend::save(const uint8_t *data, size_t len) { return fp2_settings::preference_save(this->key, data, len); }
bool ESP32PreferenceBackend::load(uint8_t *data, size_t len) { return fp2_settings::preference_load(this->key, data, len); }
void ESP32Preferences::open() { this->nvs_handle = 0; }
ESPPreferenceObject ESP32Preferences::make_preference(size_t, uint32_t type, bool) {
  auto *backend = new ESP32PreferenceBackend();
  backend->key = type;
  return ESPPreferenceObject(backend);
}
ESPPreferenceObject ESP32Preferences::make_preference(size_t length, uint32_t type) { return this->make_preference(length, type, true); }
bool ESP32Preferences::load_from_key(uint32_t type, uint8_t *data, size_t len) { return fp2_settings::preference_load(type, data, len); }
bool ESP32Preferences::sync() { return fp2_settings::preference_sync(); }
bool ESP32Preferences::reset() { return false; }
static ESP32Preferences s_preferences;
ESP32Preferences *get_preferences() { return &s_preferences; }
void setup_preferences() { s_preferences.open(); global_preferences = &s_preferences; }
}
namespace esphome { ESPPreferences *global_preferences; }
#endif
"""


def patch(project):
    path = Path(project) / "src/esphome/components/esp32/preferences.cpp"
    original = path.read_bytes()
    if original == STUB.encode():
        patch_hal(project)
        patch_web_ota(project)
        return
    if hashlib.sha256(original).hexdigest() != ORIGINAL_SHA256:
        raise RuntimeError(
            "FP2 storage guard: unexpected ESPHome preferences source; refuse build"
        )
    path.write_text(STUB)
    print("FP2: nonpersistent preferences guard applied to generated source")
    patch_hal(project)
    patch_web_ota(project)


HAL_SHA256 = "8c466270d6a8b89cc47c671cd168e472551b48b7997440d7f41b9a7e7610fd1a"
HAL_CALL = "  esp_ota_mark_app_valid_cancel_rollback();"
HAL_REPLACEMENT = (
    "  // FP2 firmware: preserve the factory OTA metadata; no mark-valid write."
)


def patch_hal(project):
    path = Path(project) / "src/esphome/components/esp32/hal.cpp"
    source = path.read_text()
    if HAL_REPLACEMENT in source and HAL_CALL not in source:
        return
    if (
        hashlib.sha256(path.read_bytes()).hexdigest() != HAL_SHA256
        or source.count(HAL_CALL) != 1
    ):
        raise RuntimeError(
            "FP2 boot metadata guard: unexpected HAL source; refuse build"
        )
    path.write_text(source.replace(HAL_CALL, HAL_REPLACEMENT))
    print("FP2: factory OTA metadata preservation guard applied")


# captive_portal always loads ota.web_server, which takes firmware uploads on POST /update from
# anyone on the open setup hotspot. The handler is never registered; updates come over the
# authenticated native OTA or the certificate-checked release OTA.
WEB_OTA_SHA256 = "c3887f3f77d3c0ddabbc68328aba1e431dc6bb02d010555fce0e9f3a1c64508b"
WEB_OTA_CALL = "  base->add_handler(new OTARequestHandler(this));  // NOLINT"
WEB_OTA_REPLACEMENT = "  (void) base;  // FP2 firmware: no firmware upload over the captive portal."


def patch_web_ota(project):
    path = Path(project) / "src/esphome/components/web_server/ota/ota_web_server.cpp"
    if not path.exists():
        return
    source = path.read_text()
    if WEB_OTA_REPLACEMENT in source and WEB_OTA_CALL not in source:
        return
    if (
        hashlib.sha256(path.read_bytes()).hexdigest() != WEB_OTA_SHA256
        or source.count(WEB_OTA_CALL) != 1
    ):
        raise RuntimeError("FP2 web OTA guard: unexpected source; refuse build")
    path.write_text(source.replace(WEB_OTA_CALL, WEB_OTA_REPLACEMENT))
    print("FP2: captive portal firmware upload removed")
