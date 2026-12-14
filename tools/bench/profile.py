"""Private device configuration and offline flash refusal rules."""

from dataclasses import dataclass, asdict, replace
import hashlib
import json
import os
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[2]
FLASH_BYTES = 0x800000
# Preserve both loaders, first-stage inputs/settings and the normal factory fallback.
BOOT_REGIONS = (
    (0, 0x30000),
    (0x30000, 0x38000),
    (0x40000, 0x100000),
    (0x2C0000, 0x2D2000),
    (0x380000, 0x392000),
    (0x510000, 0x511000),
)


class BenchError(ValueError):
    def __init__(self, message, code=3):
        super().__init__(message)
        self.code = code


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def write_json(path, value):
    """Atomic private checkpoints; never put key material in value."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    temporary = path.with_name(path.name + ".tmp")
    with open(temporary, "w", opener=lambda p, f: os.open(p, f, 0o600)) as stream:
        json.dump(value, stream, indent=2, sort_keys=True, allow_nan=False)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    temporary.replace(path)


@dataclass(frozen=True)
class Profile:
    path: Path
    name: str
    host: str
    serial: str
    flash_chip: str
    secrets_file: Path
    known_good: Path
    known_good_sha256: str
    application_bundle: Path | None = None
    vendor_bundle: Path = ROOT / ".tools/build-driver/vendor.bundle"
    adopt_image: Path | None = None
    adopt_image_sha256: str | None = None
    adopt_revision: str | None = None
    recover_before_upload: bool = False
    port: int = 6053
    spispeed: str = "4M"
    flashrom: str = "flashrom"
    key_name: str = "api_encryption_key"
    expected_fps: float = 10.0
    fps_tolerance: float = 0.05
    connect_timeout: float = 15
    action_timeout: float = 20
    upload_timeout: float = 1200
    programmer_timeout: float = 600
    build_timeout: float = 1800
    trial_timeout: float = 100
    retries: int = 2
    previous_generation: int = 0
    next_generation: int = 1

    @classmethod
    def load(cls, path):
        path = Path(path).expanduser().resolve()
        data = json.loads(path.read_text())
        if data.pop("version", None) != 1:
            raise BenchError("device profile requires version 1", 2)
        for name in ("secrets_file", "known_good"):
            if name not in data:
                raise BenchError(f"profile is missing {name}", 2)
        for name in (
            "secrets_file",
            "known_good",
            "application_bundle",
            "vendor_bundle",
            "adopt_image",
        ):
            if data.get(name) is None:
                continue
            raw = data[name]
            value = Path(raw[5:] if raw.startswith("repo:") else raw).expanduser()
            base = ROOT if raw.startswith("repo:") else path.parent
            data[name] = (
                (base / value).resolve() if not value.is_absolute() else value.resolve()
            )
        try:
            result = cls(path=path, **data)
        except TypeError as exc:
            raise BenchError("invalid profile fields: " + str(exc), 2) from None
        if not re.fullmatch(r"[a-zA-Z0-9_-]+", result.name):
            raise BenchError(
                "profile name must contain only letters, digits, _ or -", 2
            )
        if (
            not result.host
            or "PLACEHOLDER" in result.host
            or not result.serial
            or not result.flash_chip
        ):
            raise BenchError(
                "fill in the explicit host, serial device and flash chip", 2
            )
        if not re.fullmatch(r"[0-9a-f]{64}", result.known_good_sha256):
            raise BenchError("known_good_sha256 must pin the verified 8-MiB backup", 2)
        if result.adopt_image and not re.fullmatch(
            r"[0-9a-f]{64}", result.adopt_image_sha256 or ""
        ):
            raise BenchError("adopt_image requires its pinned SHA-256", 2)
        if not isinstance(result.recover_before_upload, bool):
            raise BenchError("recover_before_upload must be Boolean", 2)
        if not 1 <= result.port <= 65535 or not 1 <= result.retries <= 5:
            raise BenchError("invalid port or retries (1..5)", 2)
        for field in (
            "connect_timeout",
            "action_timeout",
            "upload_timeout",
            "programmer_timeout",
            "build_timeout",
            "trial_timeout",
        ):
            if not 0 < getattr(result, field) <= 86400:
                raise BenchError(f"{field} must be finite and in (0, 86400]", 2)
        if not 0 < result.expected_fps <= 1000 or not 0 <= result.fps_tolerance < 1:
            raise BenchError("invalid expected_fps or fps_tolerance", 2)
        if not 0 <= result.previous_generation < result.next_generation <= 2049:
            raise BenchError(
                "require 0 <= previous_generation < next_generation <= 2049 (2049 means exhausted)",
                2,
            )
        return result

    def record_generation(self, current):
        if not 0 <= current <= 2048:
            raise BenchError("invalid observed generation", 2)
        if self.path.is_file():
            data = json.loads(self.path.read_text())
        else:
            data = {
                k: str(v) if isinstance(v, Path) else v
                for k, v in asdict(self).items()
                if k != "path"
            }
            data["version"] = 1
        data.update(previous_generation=current, next_generation=current + 1)
        write_json(self.path, data)
        return replace(self, previous_generation=current, next_generation=current + 1)

    def known_good_bytes(self):
        image = self.known_good.read_bytes()
        if (
            len(image) != FLASH_BYTES
            or hashlib.sha256(image).hexdigest() != self.known_good_sha256
        ):
            raise BenchError(
                "known-good image size/digest differs from the pinned profile; refusing programmer access",
                5,
            )
        return image

    def fingerprint(self):
        return hashlib.sha256(
            (self.host + ":" + str(self.port) + "|" + self.serial).encode()
        ).hexdigest()


def check_image(image, known_good, force=False):
    if len(image) != FLASH_BYTES:
        raise BenchError("programmer images must be exactly 8 MiB", 5)
    changed = [
        f"{start:#x}..{end:#x}"
        for start, end in BOOT_REGIONS
        if image[start:end] != known_good[start:end]
    ]
    if changed and not force:
        raise BenchError(
            "boot-critical/settings regions differ: "
            + ", ".join(changed)
            + "; inspect before --force",
            5,
        )
    return changed


def generation_one_available(image):
    # Restoring this exact backup must not recycle a used journal row/bank.
    import struct

    if image[0x540000:0x540020] != b"\xff" * 32:
        return False
    return all(
        struct.unpack_from("<I", image, address)[0] != 0x52325046
        for address in (0x550000, 0x6A0000)
    )


def generation_state(image):
    """Mirror release_format.h and next_record: torn records consume a slot."""
    import struct

    if len(image) != FLASH_BYTES:
        raise BenchError("generation readback must be the full8-MiB flash", 5)
    current = 0
    confirmed = 0
    for index in range(2048):
        row = image[0x540000 + 32 * index : 0x540000 + 32 * (index + 1)]
        if row != b"\xff" * 32:
            current = index + 1
    for bank, address in enumerate((0x550000, 0x6A0000)):
        magic, generation, inverse, footer = struct.unpack_from("<4I", image, address)
        if (
            magic != 0x52325046
            or footer != magic
            or inverse != generation ^ 0xFFFFFFFF
            or not 1 <= generation <= 2048
        ):
            continue
        row = struct.unpack_from("<8I", image, 0x540000 + 32 * (generation - 1))
        if row == (bank, bank ^ 0xFFFFFFFF, 0, 0, 0, 0, 0, 0):
            confirmed = max(confirmed, generation)
    return dict(current=current, next=current + 1, confirmed=confirmed)
