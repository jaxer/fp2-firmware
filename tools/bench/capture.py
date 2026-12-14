"""Offline identity checks for a capture installed outside this runner."""

import hashlib
import struct
from tools.build.images import MSS, BSS, DSS
from tools.release.inspect_radar_package import mstr
from .profile import BenchError, FLASH_BYTES, check_image


def normal_identity(image):
    try:
        info = mstr(image, 0x560000)
    except (ValueError, struct.error) as error:
        raise BenchError("invalid normal capture package: " + str(error), 5) from None
    if (
        [int(member["core_magic"], 16) for member in info["images"]] != [MSS, BSS, DSS]
        or info["size_with_crc32"] > 0x70000
        or (info["device_id"], info["shared_memory_allocation"]) != (55, 6)
    ):
        raise BenchError(
            "expected a normal MSS/BSS/DSS capture package in release A", 5
        )
    return info


def adopted_session(profile, directory):
    if profile.adopt_image is None:
        raise BenchError(
            "adoption requires profile.adopt_image and its pinned digest", 2
        )
    known = profile.known_good_bytes()
    image = profile.adopt_image.read_bytes()
    if (
        len(image) != FLASH_BYTES
        or hashlib.sha256(image).hexdigest() != profile.adopt_image_sha256
    ):
        raise BenchError(
            "prepared capture image size/digest differs from the profile", 5
        )
    check_image(image, known)
    magic, generation, inverse, footer = struct.unpack_from("<4I", image, 0x550000)
    if (
        magic != 0x52325046
        or footer != magic
        or inverse != generation ^ 0xFFFFFFFF
        or not 1 <= generation <= 2048
    ):
        raise BenchError("prepared capture image lacks a valid A release header", 5)
    record = 0x540000 + (generation - 1) * 32
    if image[record : record + 16] != struct.pack("<4I", 0, 0xFFFFFFFF, 0, 0):
        raise BenchError("prepared capture must have its A trial armed", 5)
    info = normal_identity(image)
    radio = mstr(known, 0x2D2000)["images"][1]["sha256"]
    if info["images"][1]["sha256"] != radio:
        raise BenchError("capture BSS differs from this device backup", 5)
    directory.mkdir(parents=True, exist_ok=True, mode=0o700)
    return dict(
        version=1,
        device=profile.fingerprint(),
        known_good_sha256=profile.known_good_sha256,
        phase="capturing_external",
        adopted=True,
        source_revision=profile.adopt_revision,
        image=str(profile.adopt_image),
        image_sha256=profile.adopt_image_sha256,
        normal_mstr_sha256=info["sha256"],
        generation=generation,
        output=str(directory.resolve()),
        note="Owner-declared running image; installed identity is checked from readback before replay. No device action during adoption.",
    )


def validate_readback(known, state, image):
    if len(image) != FLASH_BYTES:
        raise BenchError("adopted readback is not 8 MiB", 5)
    check_image(image, known)
    if normal_identity(image)["sha256"] != state["normal_mstr_sha256"]:
        raise BenchError(
            "running normal package differs from the adopted prepared image", 5
        )
