"""ESP32 product exports; compile-only images have their own never-flash owner."""

from tools.build.repository import ROOT


def esp32_app(profile="normal"):
    folders = {
        "normal": ".tools/esp32-firmware",
        "recovery": ".tools/radar-recovery-firmware",
        "loader_install": ".tools/loader-install-firmware",
        "release": ".tools/release-firmware",
    }
    if profile not in folders:
        raise ValueError("unknown ESP32 product profile: " + profile)
    return ROOT / folders[profile] / "fp2-esp32.bin"
