"""ESPHome build guard that patches only a known preferences source."""

from pathlib import Path
import tempfile
import unittest

from tools.build import storage_guard as guard


class StorageBuildGuard(unittest.TestCase):
    def test_unknown_generated_source_is_not_replaced(self):
        with tempfile.TemporaryDirectory() as td:
            target = Path(td) / "src/esphome/components/esp32/preferences.cpp"
            target.parent.mkdir(parents=True)
            target.write_text("unreviewed preferences source")
            before = target.read_bytes()
            with self.assertRaises(RuntimeError):
                guard.patch(td)
            self.assertEqual(target.read_bytes(), before)

    def test_guard_is_idempotent_after_reviewed_replacement(self):
        with tempfile.TemporaryDirectory() as td:
            target = Path(td) / "src/esphome/components/esp32/preferences.cpp"
            target.parent.mkdir(parents=True)
            target.write_text(guard.STUB)
            hal = target.parent / "hal.cpp"
            hal.write_text(guard.HAL_REPLACEMENT)
            guard.patch(td)
            self.assertEqual(target.read_text(), guard.STUB)

    def test_unreviewed_hal_is_not_replaced(self):
        with tempfile.TemporaryDirectory() as td:
            target = Path(td) / "src/esphome/components/esp32/hal.cpp"
            target.parent.mkdir(parents=True)
            target.write_text("unreviewed HAL source")
            before = target.read_bytes()
            with self.assertRaises(RuntimeError):
                guard.patch_hal(td)
            self.assertEqual(target.read_bytes(), before)

    def test_stub_routes_preferences_to_the_settings_store_not_the_factory_nvs(self):
        for call in ("preference_load", "preference_save", "preference_sync"):
            self.assertIn("fp2_settings::" + call, guard.STUB)
        for nvs in ("nvs_open", "nvs_set", "nvs_commit", "nvs_flash"):
            self.assertNotIn(nvs, guard.STUB)

    def test_patch_without_web_server_ota_source_still_succeeds(self):
        with tempfile.TemporaryDirectory() as td:
            target = Path(td) / "src/esphome/components/esp32/preferences.cpp"
            target.parent.mkdir(parents=True)
            target.write_text(guard.STUB)
            (target.parent / "hal.cpp").write_text(guard.HAL_REPLACEMENT)
            guard.patch(td)
            self.assertFalse((Path(td) / "src/esphome/components/web_server").exists())

    def test_web_ota_upload_handler_is_removed_only_from_the_reviewed_source(self):
        with tempfile.TemporaryDirectory() as td:
            target = Path(td) / "src/esphome/components/web_server/ota/ota_web_server.cpp"
            target.parent.mkdir(parents=True)
            target.write_text("unreviewed web OTA source\n" + guard.WEB_OTA_CALL)
            before = target.read_bytes()
            with self.assertRaises(RuntimeError):
                guard.patch_web_ota(td)
            self.assertEqual(target.read_bytes(), before)
            # Already replaced: idempotent.
            target.write_text(guard.WEB_OTA_REPLACEMENT)
            guard.patch_web_ota(td)
            self.assertEqual(target.read_text(), guard.WEB_OTA_REPLACEMENT)
