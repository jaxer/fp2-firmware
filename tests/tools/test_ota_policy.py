"""ESPHome OTA build policy: only the normal profile may enable native OTA."""

import unittest

from tools.build.ota_policy import audit_ota_main, audit_ota_defines

MAIN = """new(normal_ota) esphome::ESPHomeOTAComponent();
normal_ota->set_port(3232);
normal_ota->set_auth_password("isolated-test-password");
onboarding->set_ota(normal_ota);"""
DEFINES = "#define USE_OTA\n#define USE_OTA_PASSWORD\n#define USE_OTA_VERSION 2\n"


class NativeOTAPolicy(unittest.TestCase):
    def test_normal_app_only_native_ota(self):
        audit_ota_main("normal", MAIN)
        audit_ota_defines("normal", DEFINES)

    def test_https_ota_only_in_the_released_image(self):
        release = MAIN + "\nnew(ota_http) esphome::ota::OtaHttpRequestComponent();"
        audit_ota_main("normal", release, release=True)
        with self.assertRaises(ValueError):
            audit_ota_main("normal", release)
        with self.assertRaises(ValueError):
            audit_ota_main("normal", MAIN, release=True)

    def test_password_must_come_from_onboarding(self):
        with self.assertRaises(ValueError):
            audit_ota_main("normal", MAIN.replace("->set_ota(normal_ota)", ""))

    def test_web_ota_component_is_allowed_but_safe_mode_is_not(self):
        audit_ota_main("normal", MAIN + "\nnew(w) esphome::ota::WebServerOTAComponent();")
        with self.assertRaises(ValueError):
            audit_ota_main("normal", MAIN + "\nnew(s) esphome::SafeModeComponent();")

    def test_other_profiles_cannot_enable_ota(self):
        for profile in ["passive", "mvp", "i2c-diagnostic"]:
            audit_ota_main(profile, "")
            audit_ota_defines(profile, "")
            with self.assertRaises(ValueError):
                audit_ota_main(profile, MAIN)
            with self.assertRaises(ValueError):
                audit_ota_defines(profile, DEFINES)

    def test_password_port_and_component_required(self):
        for main in [
            "",
            MAIN.replace("3232", "80"),
            MAIN.replace("isolated-test-password", ""),
            MAIN + MAIN,
        ]:
            with self.assertRaises(ValueError):
                audit_ota_main("normal", main)

    def test_partition_writes_rollback_and_counters_rejected(self):
        for capability in ["USE_OTA_PARTITIONS", "USE_OTA_ROLLBACK", "USE_SAFE_MODE"]:
            with self.assertRaises(ValueError):
                audit_ota_defines("normal", DEFINES + "#define " + capability + "\n")
        for define in ["USE_OTA", "USE_OTA_PASSWORD", "USE_OTA_VERSION 2"]:
            with self.assertRaises(ValueError):
                audit_ota_defines(
                    "normal", DEFINES.replace("#define " + define + "\n", "")
                )
