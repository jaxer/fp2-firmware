"""Extract a supported vendor radar OTA bundle from an owner's ESP32 flash backup."""

from pathlib import Path
import argparse
import hashlib
from tools.build.images import (
    inspect,
    SUPPORTED_BUNDLE_SHA256,
    PUBLIC_VENDOR_BUNDLE_SHA256,
)


def extract(source):
    if len(source) != 0x1000000:
        raise ValueError(
            "requires an original 16-MiB ESP32 backup, not the 8-MiB radar NOR"
        )
    bundle = source[0x433000 : 0x433000 + 0x250011]
    if inspect(bundle)["sha256"] not in (
        SUPPORTED_BUNDLE_SHA256,
        PUBLIC_VENDOR_BUNDLE_SHA256,
    ):
        raise ValueError(
            "unsupported vendor bundle identity; do not use a modified installed bundle"
        )
    return bundle


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("backup", type=Path)
    p.add_argument("--output", type=Path, required=True)
    a = p.parse_args(argv)
    try:
        data = extract(a.backup.read_bytes())
        a.output.parent.mkdir(parents=True, exist_ok=True)
        with a.output.open("xb") as f:
            f.write(data)
        a.output.chmod(0o600)
        print(
            f"{a.output}: {len(data)} bytes SHA-256 {hashlib.sha256(data).hexdigest()}"
        )
    except (OSError, ValueError) as error:
        p.exit(2, str(error) + "\n")


if __name__ == "__main__":
    main()
