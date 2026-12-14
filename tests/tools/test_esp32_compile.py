"""Compile-check preparation is offline, secret-free, and separate from provisioning."""

import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from tools.build.esp32_compile import (
    FIXTURES,
    ROOT,
    PROFILE_ROOT,
    COMPONENT_ROOT,
    COMPONENT_ROOTS,
    discard_images,
    environment,
    prepare,
    read,
    require_product_pin,
    run,
    substitute,
)


class CompileCheckTests(unittest.TestCase):
    def test_public_profiles_only_and_same_product_options(self):
        reads = []

        def recording_read(name):
            reads.append(name)
            return read(name)

        for profile in ("normal", "recovery"):
            reads.clear()
            with (
                self.subTest(profile=profile),
                tempfile.TemporaryDirectory() as name,
                patch("tools.build.esp32_compile.read", recording_read),
            ):
                config, digests = prepare(Path(name), profile)
                self.assertIn("NEVER FLASH", config.read_text())
                self.assertIn("fp2-normal.yaml", digests)
                self.assertEqual(
                    "fp2-radar-recovery.yaml" in digests, profile == "recovery"
                )
                self.assertTrue(all("secret" not in p.lower() for p in reads))
                placeholders = json.loads((FIXTURES / "placeholders.json").read_text())
                for filename in digests:
                    staged = config.parent / filename
                    original = (ROOT / PROFILE_ROOT / filename).read_text()
                    self.assertEqual(
                        staged.read_text(), substitute(original, placeholders)
                    )
                    self.assertNotIn("!secret", staged.read_text())
                for root in COMPONENT_ROOTS:
                    for original in (ROOT / root).glob("*.cpp"):
                        copied = Path(name) / "source" / root / original.name
                        self.assertEqual(original.read_bytes(), copied.read_bytes())
                    self.assertTrue(
                        (Path(name) / "source" / root / "__init__.py").is_file()
                    )

    def test_staged_configuration_points_at_the_copied_component(self):
        import re

        with tempfile.TemporaryDirectory() as name:
            require_product_pin()
            config, _ = prepare(Path(name), "recovery")
            base = (config.parent / "fp2-base.yaml").read_text()
            paths = re.findall(r"(?m)^\s*path:\s*([^#\n]+)", base)
            self.assertEqual(len(paths), 1)
            self.assertTrue(
                (config.parent / paths[0].strip() / "fp2/__init__.py").is_file()
            )
            self.assertTrue((Path(name) / "source" / COMPONENT_ROOT).is_dir())
            self.assertIn("fp2_onboarding", base)
            self.assertTrue(
                (config.parent / paths[0].strip() / "fp2_onboarding/__init__.py").is_file()
            )
            self.assertNotIn("!secret", base)

    def test_missing_input_is_an_error(self):
        with self.assertRaises(FileNotFoundError):
            read("missing.py")

    def test_unknown_secret_fails_closed(self):
        with self.assertRaisesRegex(ValueError, "no public placeholder"):
            substitute("password: !secret new_owner_value", {})
        with self.assertRaisesRegex(ValueError, "unsupported secret syntax"):
            substitute("password: !secret [not-supported]", {})

    def test_private_and_escaping_sources_are_refused_before_open(self):
        for path in (
            "firmware/secrets.yaml",
            "../owner.yaml",
            str(ROOT / "owner.yaml"),
        ):
            with (
                self.subTest(path=path),
                patch.object(Path, "read_bytes") as read_bytes,
            ):
                with self.assertRaises(ValueError):
                    read(path)
                read_bytes.assert_not_called()

    def test_owned_output_required(self):
        with tempfile.TemporaryDirectory() as name:
            output = Path(name)
            (output / "keep").write_text("unrelated work")
            with self.assertRaisesRegex(ValueError, "not an owned"):
                prepare(output, "normal")
            self.assertEqual((output / "keep").read_text(), "unrelated work")

    def test_all_generated_flash_images_removed_but_size_evidence_retained(self):
        with tempfile.TemporaryDirectory() as name:
            build = Path(name)
            (build / "bootloader").mkdir()
            for path in (
                "firmware.ota.bin",
                "bootloader/bootloader.bin",
                "firmware.elf",
                "sizes.json",
            ):
                (build / path).touch()
            discard_images(build)
            self.assertEqual(list(build.rglob("*.bin")), [])
            self.assertTrue((build / "firmware.elf").exists())
            self.assertTrue((build / "sizes.json").exists())

    def test_tool_installs_are_local_and_framework_override_is_not_inherited(self):
        with patch.dict(
            "os.environ",
            {
                "IDF_PATH": str(ROOT / ".tools/unrelated"),
                "IDF_TOOLS_PATH": str(ROOT / ".tools/unrelated"),
            },
        ):
            env = environment()
        self.assertNotIn("IDF_PATH", env)
        self.assertNotIn("IDF_TOOLS_PATH", env)
        for key in (
            "ESPHOME_ESP_IDF_PREFIX",
            "ESPHOME_DATA_DIR",
            "PLATFORMIO_CORE_DIR",
            "PIP_CACHE_DIR",
            "UV_CACHE_DIR",
            "UV_PYTHON_INSTALL_DIR",
            "IDF_COMPONENT_CACHE_PATH",
            "CCACHE_DIR",
            "XDG_CACHE_HOME",
        ):
            self.assertTrue(Path(env[key]).is_relative_to(ROOT / ".tools"), key)
        # The product wrapper's version is independent evidence, not a second default.
        require_product_pin()

    def test_product_pin_drift_fails_before_installing(self):
        with (
            patch(
                "tools.build.esp32_compile.read",
                return_value=b'VERSION = "a-new-version"',
            ),
            self.assertRaisesRegex(ValueError, "pin changed"),
        ):
            require_product_pin()

    def test_project_command_dispatches_the_profile(self):
        import project

        with patch("tools.build.esp32_compile.run") as compile_only:
            project.main(["esp32", "--profile", "recovery", "compile"])
        compile_only.assert_called_once()
        self.assertEqual(compile_only.call_args.args, ("recovery",))

    def test_output_escape_is_rejected_before_provisioning(self):
        with (
            tempfile.TemporaryDirectory() as name,
            patch("tools.build.esp32_compile.provision") as install,
        ):
            with self.assertRaisesRegex(ValueError, "output must be below"):
                run(output=name)
            install.assert_not_called()
