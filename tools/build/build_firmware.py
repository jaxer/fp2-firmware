#!/usr/bin/env python3
"""Build the ESP32 app with pinned storage guards; never contact hardware."""

import hashlib
import os
import json
import shutil
import struct
import re
import subprocess
from pathlib import Path
from tools.build.toolchain import xtensa_tool
from tools.build.locations import esp32_app

from esphome import __main__ as cli, const
from esphome.core import CORE
from tools.build.storage_guard import (
    patch,
    STUB,
    HAL_CALL,
    HAL_REPLACEMENT,
    WEB_OTA_CALL,
    WEB_OTA_REPLACEMENT,
)
from tools.build.ota_policy import audit_ota_main, audit_ota_defines

ROOT = Path(__file__).resolve().parents[2]
SLOT_BYTES = 0x200000
VERSION = "2026.8.2"
compile_program = cli.compile_program


def wire_contract_sources():
    projection = json.loads((ROOT / "contracts/esp32_headers.json").read_text())
    if projection["version"] != 1:
        raise ValueError("unsupported wire contract projection")
    return [ROOT / relative for relative in projection["headers"]]


def audit(project, recovery=False, loader_install=False, radar_firmware=None, release=False, seeded=False):
    main = (project / "src/main.cpp").read_text()
    defines = (project / "src/esphome/core/defines.h").read_text()
    if (project / "src/esphome/components/esp32/preferences.cpp").read_text() != STUB:
        raise ValueError("Storage guard is absent")
    hal = (project / "src/esphome/components/esp32/hal.cpp").read_text()
    if HAL_CALL in hal or HAL_REPLACEMENT not in hal:
        raise ValueError("Boot metadata guard is absent")
    web_ota = (project / "src/esphome/components/web_server/ota/ota_web_server.cpp").read_text()
    if WEB_OTA_CALL in web_ota or WEB_OTA_REPLACEMENT not in web_ota:
        raise ValueError("Captive portal firmware upload guard is absent")
    audit_ota_main("normal", main, release)
    audit_ota_defines("normal", defines)
    for forbidden in [r"\bweb_server::WebServer\b", r"GPIO13"]:
        if re.search(forbidden, main):
            raise ValueError("Unexpected interface: " + forbidden)
    # Generic image: no network or credentials compiled in; only a --seed build carries them.
    if main.count("fp2_onboarding::Onboarding(") != 1 or "captive_portal::CaptivePortal(" not in main:
        raise ValueError("Onboarding and the captive portal are required")
    if re.search(r"set_noise_psk\(|->add_sta\(", main):
        raise ValueError("Network credentials compiled into the image")
    if ("->seed()." in main) != seeded:
        raise ValueError("Seed presence differs from the build request")
    if release and 'normal_ota->set_auth_password("replaced-at-boot");' not in main:
        raise ValueError("A released image carries no OTA password")
    if ("#define USE_FP2_RADAR_RECOVERY" in defines) != recovery:
        raise ValueError("Unexpected radar recovery profile")
    if ("#define USE_FP2_RADAR_FIRMWARE" in defines) != bool(radar_firmware):
        raise ValueError("Unexpected embedded radar firmware")
    if ("#define USE_FP2_LOADER_INSTALL" in defines) != loader_install:
        raise ValueError("Unexpected loader install profile")
    if loader_install and (
        main.count("radar->set_loader_install_image(&fp2_loader_install_image)") != 1
        or main.count("radar->prepare_loader_install()") != 1
        or main.count("radar->start_loader_install()") != 1
        or not re.search(r"wifi_\w+->set_reboot_timeout\(0\);", main)
        or not re.search(r"api_\w+->set_reboot_timeout\(0\);", main)
    ):
        raise ValueError(
            "Loader-install profile needs the generated image, both actions and disabled network reboots"
        )
    if main.count("set_enable_target_events(true)") != 1:
        raise ValueError("Target events are not enabled exactly once")
    expected = [
        (1, 2, 0x9000, 0x8000, "nvs"),
        (1, 0, 0x11000, 0x2000, "otadata"),
        (1, 1, 0x13000, 0x1000, "phy_init"),
        (0, 16, 0x20000, 0x200000, "aqara_fw1"),
        (0, 17, 0x220000, 0x200000, "aqara_fw2"),
        (0, 32, 0x420000, 0x13000, "test"),
        (1, 254, 0x433000, 0x400000, "mcu_ota"),
        (1, 2, 0x833000, 0x6000, "fctry"),
    ]
    table = (project / "build/partition_table/partition-table.bin").read_bytes()
    rows = []
    for offset in range(0, len(table), 32):
        if table[offset : offset + 2] != b"\xaa\x50":
            break
        magic, kind, subtype, address, size, label, flags = struct.unpack_from(
            "<HBBII16sI", table, offset
        )
        if flags:
            raise ValueError("Unexpected partition flags")
        rows.append((kind, subtype, address, size, label.split(b"\0")[0].decode()))
    if rows != expected:
        raise ValueError("Partition layout differs from supported factory layout")
    app = project / "build/firmware.ota.bin"
    if not app.exists() or not 0 < app.stat().st_size <= SLOT_BYTES:
        raise ValueError("App does not fit a factory OTA slot")
    print(f"App image {app.stat().st_size} bytes; factory OTA slot {SLOT_BYTES} bytes")
    symbols = subprocess.check_output(
        [str(xtensa_tool("nm")), str(project / "build/firmware.elf")], text=True
    )
    if re.search(
        r"\b(?:nvs_flash_erase(?:_partition)?|esp_ota_mark_app_valid_cancel_rollback)$",
        symbols,
        re.M,
    ):
        raise ValueError("Forbidden automatic storage/boot-metadata writer linked")
    sdk = (project / f"sdkconfig.{CORE.name}").read_text()
    for option in [
        "CONFIG_FREERTOS_UNICORE=y",
        "CONFIG_ESP_SYSTEM_SINGLE_CORE_MODE=y",
        "# CONFIG_ESP_PHY_CALIBRATION_AND_DATA_STORAGE is not set",
        "# CONFIG_SECURE_BOOT is not set",
        "# CONFIG_FLASH_ENCRYPTION_ENABLED is not set",
    ]:
        if option not in sdk:
            raise ValueError("Unexpected SDK configuration: " + option)
    for component in ("fp2", "fp2_onboarding"):
        for source in (ROOT / "esp32/components" / component).iterdir():
            if (
                source.suffix in (".cpp", ".h")
                and (project / "src/esphome/components" / component / source.name).read_bytes()
                != source.read_bytes()
            ):
                raise ValueError("Generated component source is stale: " + source.name)
    for source in wire_contract_sources():
        if (
            project / "src/esphome/components/fp2" / source.name
        ).read_bytes() != source.read_bytes():
            raise ValueError("Generated wire contract is stale: " + source.name)
    target = esp32_app(
        "release" if release else "loader_install" if loader_install else "recovery" if recovery else "normal"
    )
    out = target.parent
    out.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(app, target)
    sources = list((ROOT / "esp32/components/fp2").glob("*")) + list(
        (ROOT / "esp32/components/fp2_onboarding").glob("*")
    ) + list(
        (ROOT / "esp32/profiles").glob("*.yaml")
    )
    sources += [
        ROOT / "tools/build/build_firmware.py",
        ROOT / "tools/build/storage_guard.py",
        ROOT / "tools/build/ota_policy.py",
        ROOT / "tools/build/toolchain.py",
        ROOT / "esp32/profiles/factory-partitions.csv",
    ]
    sources += wire_contract_sources() + [ROOT / "contracts/esp32_headers.json"]
    if radar_firmware:
        sources.append(Path(radar_firmware))
    if loader_install:
        sources.append(
            ROOT / "esp32/profiles/.loader-install/fp2_loader_install_image.h"
        )
    manifest = {
        "esphome": VERSION,
        "app_bytes": app.stat().st_size,
        "app_sha256": hashlib.sha256(app.read_bytes()).hexdigest(),
        "kind": "app-only; never flash at address zero",
        "profile": target.parent.name,
        "seeded": seeded,
        "source_sha256": {
            (str(p.relative_to(ROOT)) if p.is_relative_to(ROOT) else p.name): hashlib.sha256(
                p.read_bytes()
            ).hexdigest()
            for p in sorted(sources)
            if p.is_file() and p.name != "secrets.yaml"
        },
    }
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")


def guarded_compile(
    args, config, recovery=False, loader_install=False, radar_firmware=None, release=False, seeded=False
):
    project = Path(CORE.build_path).resolve()
    profile = (
        "fp2-release"
        if release
        else "fp2-loader-install"
        if loader_install
        else "fp2-radar-recovery"
        if recovery
        else "fp2"
    )
    relative = f"esp32/profiles/.esphome/build/{profile}"
    if project != ROOT / relative:
        raise ValueError("Unexpected build directory")
    patch(project)
    audit_ota_main("normal", (project / "src/main.cpp").read_text(), release)
    result = compile_program(args, config)
    if result == 0:
        (project / "build/firmware.factory.bin").unlink(missing_ok=True)
        audit(project, recovery, loader_install, radar_firmware, release, seeded)
    return result


if __name__ == "__main__":
    if const.__version__ != VERSION:
        raise SystemExit("Requires ESPHome==" + VERSION)
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--name", default="fp2", help="ESPHome node name / hostname")
    parser.add_argument(
        "--friendly-name", default="FP2", help="name shown in Home Assistant"
    )
    profiles = parser.add_mutually_exclusive_group()
    profiles.add_argument(
        "--radar-recovery",
        action="store_true",
        help="Build the opt-in radar recovery profile",
    )
    profiles.add_argument(
        "--loader-install",
        action="store_true",
        help="Build the per-device loader install profile",
    )
    profiles.add_argument(
        "--release",
        action="store_true",
        help="Build the released generic image (needs --radar-firmware)",
    )
    parser.add_argument("--version", default="dev", help="release version shown by the update entity")
    parser.add_argument("--manifest-url", help="release manifest the update entity reads")
    parser.add_argument(
        "--seed",
        action="store_true",
        help="Carry esp32/profiles/secrets.yaml, --name and --friendly-name as onboarding seeds: "
        "for the build that replaces an older credential-baked image. Never publish such an image.",
    )
    parser.add_argument(
        "--radar-firmware",
        type=Path,
        help="Embed this radar-firmware.bin; the ESP32 then offers it as an update (needs --radar-recovery)",
    )
    options = parser.parse_args()
    if options.release and options.radar_firmware is None:
        raise SystemExit("--release requires --radar-firmware")
    if options.release and options.seed:
        raise SystemExit("a released image carries no seed")
    if not re.fullmatch(r"[0-9A-Za-z.+-]{1,32}", options.version):
        raise SystemExit("--version: letters, digits, '.', '+' and '-' only")
    if options.radar_firmware is not None:
        if not (options.radar_recovery or options.release):
            raise SystemExit("--radar-firmware requires --radar-recovery or --release")
        options.radar_firmware = options.radar_firmware.resolve()
        if not options.radar_firmware.is_file():
            raise SystemExit("--radar-firmware: no such file")
    if not re.fullmatch(r"[a-z0-9](?:[a-z0-9-]{0,22}[a-z0-9])?", options.name):
        raise SystemExit("--name must be a lowercase hostname, e.g. fp2-2")
    if options.release:
        profile = "fp2-release.yaml"
    elif options.loader_install:
        profile = "fp2-loader-install.yaml"
    else:
        profile = (
            "fp2-radar-recovery.yaml" if options.radar_recovery else "fp2-normal.yaml"
        )
    seed = []
    if options.seed:
        secrets = ROOT / "esp32/profiles/secrets.yaml"
        if not secrets.is_file():
            raise SystemExit("--seed needs esp32/profiles/secrets.yaml")
        seed = ["-s", "seed_file", str(secrets)]
    release = []
    if options.release:
        release = ["-s", "version", options.version]
        if options.manifest_url:
            release += ["-s", "manifest_url", options.manifest_url]
    cli.compile_program = lambda args, config: guarded_compile(
        args,
        config,
        options.radar_recovery or options.loader_install or options.release,
        options.loader_install,
        options.radar_firmware,
        options.release,
        options.seed,
    )
    raise SystemExit(
        cli.run_esphome(
            [
                "esphome",
                "-s",
                "name",
                options.name,
                "-s",
                "friendly_name",
                options.friendly_name,
                *(
                    ["-s", "radar_firmware", str(options.radar_firmware)]
                    if options.radar_firmware
                    else []
                ),
                "-s",
                "compile_jobs",
                str(min(4, os.cpu_count() or 1)),
                *seed,
                *release,
                "compile",
                str(ROOT / "esp32/profiles" / profile),
            ]
        )
    )
