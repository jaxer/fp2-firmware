"""Build a private loader overlay for one supported FP2, using local backups."""

from pathlib import Path

import argparse
import hashlib
import os

from tools.release.inspect_radar_bundle import (
    BUNDLE_SIZE,
    CRC_OFFSET,
    envelope_candidate,
    inspect,
)
from tools.release.inspect_radar_package import mstr
from tools.release.pack_radar_image import MSS
from tools.release.radar_layout import (
    PACKAGE_OFFSETS,
    PARTITION_OFFSET,
    validate_source,
)


NEWER_FIRST_STAGE = "6f551edf64fc89b0c266657bc50e5f25733bd11b560f906664e8de27ea75fa85"
# Boots a staged loader as soon as its header is complete: a transfer interrupted while the
# loader itself is being written leaves no factory fallback, only a wired restore.
OLDER_FIRST_STAGE = "1e30fe3809fa0e5ef8cd16fb26d46bfd69c36ae17eae5b6ddb6bb08328c94e71"


def prepare(esp32, radar, stage, mac, older_first_stage=False):
    validate_source(esp32)
    if len(radar) != 0x800000 or len(mac) != 6:
        raise ValueError("requires a complete radar backup and the target ESP32 MAC")
    boot = mstr(radar, 0)
    stages = [image["sha256"] for image in boot["images"]]
    if stages == [OLDER_FIRST_STAGE] and not older_first_stage:
        raise ValueError(
            "radar backup has the older first stage, which cannot fall back to the "
            "factory applications if the transfer is interrupted; "
            "--accept-older-first-stage takes that risk"
        )
    if stages not in ([NEWER_FIRST_STAGE], [OLDER_FIRST_STAGE]):
        raise ValueError("radar backup does not have a known first stage")
    boot_bytes = radar[: boot["size_with_crc32"]]
    factory = esp32[PARTITION_OFFSET : PARTITION_OFFSET + BUNDLE_SIZE]
    package = mstr(stage, 0)
    if (
        len(stage) != mstr(factory, 0)["size_with_crc32"]
        or len(stage) != package["size_with_crc32"]
        or [int(image["core_magic"], 16) for image in package["images"]] != [MSS]
    ):
        raise ValueError("source stage does not fit the factory staged-loader package")
    installed = radar[0x2C0000 : 0x2C0000 + BUNDLE_SIZE]
    inspect(installed)
    if factory[: len(stage)] != installed[: len(stage)]:
        raise ValueError(
            "backups do not agree on the installed factory staged-loader package"
        )
    _, normal_start, normal_end, *_ = PACKAGE_OFFSETS
    if installed[len(stage) : normal_start] != factory[len(stage) : normal_start] or (
        installed[normal_end:CRC_OFFSET] != factory[normal_end:CRC_OFFSET]
    ):
        raise ValueError("installed apps differ outside the expected normal app slot")
    normal = installed[normal_start:normal_end]
    mstr(normal, 0)
    candidate = envelope_candidate(installed, stage + installed[len(stage) :])
    return factory, candidate, boot_bytes, normal


def initializer(value):
    return "{" + ", ".join(f"0x{byte:02x}" for byte in value) + "}"


def emit_array(header, name, data):
    print(f"static constexpr uint8_t {name}[] = {{", file=header)
    for offset in range(0, len(data), 16):
        print("  " + initializer(data[offset : offset + 16])[1:-1] + ",", file=header)
    print("};", file=header)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--esp32-backup", type=Path, required=True)
    parser.add_argument("--radar-backup", type=Path, required=True)
    parser.add_argument("--stage", type=Path, required=True)
    parser.add_argument(
        "--mac", required=True, help="factory ESP32 base MAC in hexadecimal"
    )
    parser.add_argument(
        "--output",
        type=Path,
        required=True,
        help="private generated C++ header, must be new",
    )
    parser.add_argument(
        "--candidate-output",
        type=Path,
        help="optional private complete bundle for offline replay",
    )
    parser.add_argument(
        "--accept-older-first-stage",
        action="store_true",
        help="allow the first stage that has no factory fallback during the transfer",
    )
    args = parser.parse_args(argv)
    mac = bytes.fromhex(args.mac.replace(":", ""))
    stage = args.stage.read_bytes()
    factory, candidate, boot, normal = prepare(
        args.esp32_backup.read_bytes(),
        args.radar_backup.read_bytes(),
        stage,
        mac,
        args.accept_older_first_stage,
    )
    digest = lambda data: hashlib.sha256(data).digest()
    arrays = (candidate[CRC_OFFSET:], digest(factory), digest(candidate), digest(boot))
    with os.fdopen(
        os.open(args.output, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600), "w"
    ) as header:
        print(
            '#pragma once\n#include "esphome/components/fp2/loader_install.h"',
            file=header,
        )
        emit_array(header, "fp2_loader_install_stage", stage)
        emit_array(header, "fp2_loader_install_normal", normal)
        print(
            "static constexpr fp2_wire::LoaderInstallImage fp2_loader_install_image{",
            file=header,
        )
        print(
            "  fp2_loader_install_stage, sizeof(fp2_loader_install_stage),", file=header
        )
        print(
            "  fp2_loader_install_normal, sizeof(fp2_loader_install_normal),",
            file=header,
        )
        for array in arrays:
            print("  " + initializer(array) + ",", file=header)
        print(f"  {len(boot)}, {initializer(mac)},", file=header)
        print("};", file=header)
    if args.candidate_output:
        with os.fdopen(
            os.open(args.candidate_output, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600),
            "wb",
        ) as file:
            file.write(candidate)
    print(f"Complete candidate SHA-256 {digest(candidate).hex()}")


if __name__ == "__main__":
    main()
