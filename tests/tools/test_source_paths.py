"""Firmware source catalog (tools/build/sources.json): lookup, include flags and copies."""

import json
from pathlib import Path
import tempfile
import unittest
from tools.build.source_paths import FirmwareSources


class SourcePathsTests(unittest.TestCase):
    def test_checked_catalog_contains_existing_unique_inputs(self):
        sources = FirmwareSources()
        for row in sources.entries:
            with self.subTest(name=row["name"]):
                self.assertTrue(sources[row["name"]].is_file())
                self.assertEqual(sources / row["name"], sources[row["name"]])
        self.assertEqual(
            [p.name for p in sources.headers()],
            sorted(p.name for p in sources.headers()),
        )

    def test_namespace_rejects_ambiguous_or_escaping_inputs(self):
        valid = dict(name="a.h", path="radar/a.h", scope="radar")
        with self.assertRaisesRegex(ValueError, "duplicate"):
            FirmwareSources(entries=[valid, dict(valid, path="other/a.h")])
        for path in ("/absolute/a.h", "../a.h", "radar/b.h"):
            with self.subTest(path=path), self.assertRaisesRegex(ValueError, "invalid"):
                FirmwareSources(entries=[dict(valid, path=path)])

    def test_catalog_drives_headers_and_copy_not_directory_contents(self):
        rows = [
            dict(name="b.h", path="one/b.h", scope="radar"),
            dict(name="a.h", path="two/a.h", scope="radar"),
            dict(name="wire.h", path="contracts/wire.h", scope="contract"),
        ]
        with tempfile.TemporaryDirectory() as td:
            root = Path(td) / "source"
            root.mkdir()
            for i, row in enumerate(rows):
                p = root / row["path"]
                p.parent.mkdir(parents=True, exist_ok=True)
                p.write_bytes(bytes([i]))
            (root / "one/unlisted.h").write_bytes(b"unlisted fixture")
            sources = FirmwareSources(root, entries=rows)
            self.assertEqual([p.name for p in sources.glob("*.h")], ["a.h", "b.h"])
            self.assertEqual(
                sources.include_flags(relative=True), ["-Ione", "-Itwo", "-Icontracts"]
            )
            copy = sources.copy_to(Path(td) / "snapshot")
            for row in rows:
                self.assertEqual(
                    copy[row["name"]].read_bytes(), sources[row["name"]].read_bytes()
                )
            self.assertFalse((copy.root / "one/unlisted.h").exists())
            self.assertEqual(
                json.loads((copy.root / "tools/build/sources.json").read_text()), rows
            )
