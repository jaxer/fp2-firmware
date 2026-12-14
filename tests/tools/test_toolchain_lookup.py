"""Local public SDK fixture paths only; no package installation or device."""

from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from tools.build import toolchain


class ToolchainLookupTests(unittest.TestCase):
    def test_explicit_and_worktree_tools_precede_the_global_cache(self):
        with tempfile.TemporaryDirectory() as name:
            root = Path(name).resolve()
            local = root / ".tools/esp32-compile/idf/tools/xtensa-esp-elf/version/bin"
            explicit = root / "explicit"
            global_ = root / "global"
            for path in (local, explicit, global_):
                path.mkdir(parents=True)
                (path / "xtensa-esp32-elf-gcc").write_text("isolated compiler fixture")
            with (
                patch.object(toolchain, "ROOT", root),
                patch.object(
                    toolchain.shutil,
                    "which",
                    return_value=str(global_ / "xtensa-esp32-elf-gcc"),
                ),
            ):
                with patch.dict(
                    toolchain.os.environ, {"XTENSA_TOOL_BIN": str(explicit)}
                ):
                    self.assertEqual(
                        toolchain.xtensa_tool("gcc"), explicit / "xtensa-esp32-elf-gcc"
                    )
                with patch.dict(toolchain.os.environ, {}, clear=True):
                    self.assertEqual(
                        toolchain.xtensa_tool("gcc"), local / "xtensa-esp32-elf-gcc"
                    )
