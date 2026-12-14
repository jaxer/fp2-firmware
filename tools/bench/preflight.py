"""Offline inputs and toolchains; call before opening a device session."""

import importlib.util
import os
import shutil
from tools.build.images import (
    inspect,
    SUPPORTED_BUNDLE_SHA256,
    PUBLIC_VENDOR_BUNDLE_SHA256,
)
from .profile import BenchError

BUNDLE_HELP = (
    "Derive the 0x250011-byte vendor radar OTA bundle from your own ORIGINAL "
    "16-MiB ESP32 backup at offset 0x433000: python3 project.py device vendor-bundle "
    "ESP32-BACKUP.bin --output .tools/build-driver/vendor.bundle. "
    "An 8-MiB radar NOR backup is not that bundle; see docs/developers/build.md."
)


def vendor_bundle_bytes(profile):
    field = "application_bundle" if profile.application_bundle else "vendor_bundle"
    path = getattr(profile, field)
    if not path.is_file():
        raise BenchError(f"profile.{field}: missing file {path}. " + BUNDLE_HELP, 2)
    try:
        data = path.read_bytes()
        identity = inspect(data)["sha256"]
        if field == "vendor_bundle" and identity not in (
            SUPPORTED_BUNDLE_SHA256,
            PUBLIC_VENDOR_BUNDLE_SHA256,
        ):
            raise ValueError("unsupported vendor identity")
    except (OSError, ValueError) as error:
        raise BenchError(
            f"profile.{field}: invalid vendor bundle {path}: {error}. " + BUNDLE_HELP, 2
        ) from None
    return data


async def build_inputs(artifacts, *, bundle=False):
    artifacts.profile.known_good_bytes()
    if bundle:
        vendor_bundle_bytes(artifacts.profile)
    if not artifacts.profile.secrets_file.is_file():
        raise BenchError(
            f"profile.secrets_file: missing file {artifacts.profile.secrets_file}", 2
        )
    # Verification is read-only and includes compiler digests, GTRACK and version.
    await artifacts.command("project.py", "toolchains", "verify")
    if not bundle:
        replay_inputs()


def replay_inputs():
    for module in ("numpy", "unicorn"):
        if importlib.util.find_spec(module) is None:
            raise BenchError(
                f"capture replay prerequisite {module} is missing; install tools/build/requirements.txt in the project.py Python environment",
                2,
            )
    if not shutil.which(os.environ.get("CC", "cc")):
        raise BenchError(
            "capture replay requires a host C compiler (CC or cc) before device collection",
            2,
        )
    if not shutil.which(os.environ.get("CXX", "c++")):
        raise BenchError(
            "capture instruction replay requires a host C++ compiler (CXX or c++) before device collection",
            2,
        )
    from tools.build.build import prefix

    if not shutil.which(prefix("c6x") + "objdump"):
        raise BenchError(
            "capture instruction replay requires the GNU C6X objdump before device collection; set DSS_PREFIX to its toolchain prefix (docs/developers/build.md)",
            2,
        )
