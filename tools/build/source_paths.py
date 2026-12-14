"""Physical firmware files for host harnesses; target membership stays ordered.

The catalog is explicit. It does not choose compiler inputs or discover files.
GNU commands and TI speed/link manifests remain the owners of those sequences.
"""

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


class FirmwareSources:
    def __init__(self, root=ROOT, *, scope="radar", entries=None):
        self.root = Path(root)
        self.scope = scope
        if entries is None:
            entries = json.loads((self.root / "tools/build/sources.json").read_text())
        self.entries = entries
        self._files = {}
        for row in entries:
            path = Path(row["path"])
            if path.is_absolute() or ".." in path.parts or path.name != row["name"]:
                raise ValueError("invalid firmware catalog path: " + str(path))
            if row["name"] in self._files:
                raise ValueError("duplicate firmware logical name: " + row["name"])
            self._files[row["name"]] = row

    def __getitem__(self, name):
        return self.root / self.relative(name)

    # Preserve the source-reading seam used by the physics model. This is a
    # logical filename lookup, not a path-like object for compiler flags/copytree.
    __truediv__ = __getitem__

    def glob(self, pattern):
        from fnmatch import fnmatchcase

        return [
            self[r["name"]]
            for r in sorted(self.entries, key=lambda r: r["name"])
            if r["scope"] == self.scope and fnmatchcase(r["name"], pattern)
        ]

    def relative(self, name):
        """The recorded relative path, never an inferred filesystem match."""
        return self._files[str(name)]["path"]

    def headers(self):
        # Preserve the old flat-directory fingerprint order across moves.
        return [
            self[row["name"]]
            for row in sorted(self.entries, key=lambda r: r["name"])
            if row["scope"] == self.scope and row["name"].endswith(".h")
        ]

    def include_directories(self):
        paths = []
        for scope in (self.scope, *dict.fromkeys(r["scope"] for r in self.entries)):
            for row in self.entries:
                if row["scope"] == scope and row["name"].endswith(".h"):
                    directory = str(Path(row["path"]).parent)
                    if directory not in paths:
                        paths.append(directory)
        return paths

    def include_flags(self, *, relative=False):
        return [
            "-I" + str(Path(p) if relative else self.root / p)
            for p in self.include_directories()
        ]

    def copy_to(self, destination):
        """Copy catalog inputs to a caller-owned isolated source snapshot."""
        import shutil

        destination = Path(destination)
        for row in self.entries:
            target = destination / row["path"]
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(self[row["name"]], target)
        catalog = destination / "tools/build/sources.json"
        catalog.parent.mkdir(parents=True, exist_ok=True)
        catalog.write_text(json.dumps(self.entries, indent=2) + "\n")
        return FirmwareSources(destination, scope=self.scope)
