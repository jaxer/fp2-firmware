"""Prepare, install, inspect and dump the radar memory-read helper (ESP32 RAM bridge)."""

import argparse
import hashlib
import json
import sys
from pathlib import Path

from tools.device import ram_bridge as bridge
from tools.device.helper_package import load_wrapper, prepare
from tools.device.radar_memory_monitor import Monitor
from tools.device.radar_update import update_exchange
from tools.monitor.extension.build import build as build_helper_code
from tools.release.inspect_radar_bundle import envelope_candidate, inspect
from tools.release.radar_layout import PARTITION_OFFSET, PARTITION_SIZE, validate_source
from tools.release.stage_radar_application import validate_application_bundle
from tools.build.repository import ROOT

BUNDLE_SHA = "ab20b5a16b62af5b36297731566e500802348bff4c6e059dc452f911f725b406"


def prepare_bundle(backup, output):
    """Build the helper bundle for the unit that produced `backup`; no device access."""
    source = backup.read_bytes()
    validate_source(source)
    output.mkdir(parents=True, exist_ok=False)
    wrapper = output / "wrapper"
    manifest = build_helper_code(wrapper)
    raw = (wrapper / "export.bin").read_bytes()
    overlay, _, receipt = prepare(source, raw, manifest)
    bundle = envelope_candidate(
        source[PARTITION_OFFSET : PARTITION_OFFSET + PARTITION_SIZE], overlay
    )
    (output / "monitor.bin").write_bytes(bundle)
    receipt["bundle_sha256"] = hashlib.sha256(bundle).hexdigest()
    receipt["wrapper_manifest_sha256"] = hashlib.sha256(
        (wrapper / "manifest.json").read_bytes()
    ).hexdigest()
    (output / "receipt.json").write_text(json.dumps(receipt, indent=2) + "\n")
    print(
        json.dumps(
            {
                "bundle_sha256": receipt["bundle_sha256"],
                "wrapper_sha256": manifest["raw_sha256"],
                "bytes": len(bundle),
                "device_access": False,
            }
        )
    )


def parse(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest="action", required=True)
    prepare_parser = actions.add_parser(
        "prepare", help="build the helper bundle from a factory backup"
    )
    prepare_parser.add_argument("backup", type=Path)
    prepare_parser.add_argument(
        "--output", type=Path, default=ROOT / ".tools/radar-image"
    )
    for name, text in (
        ("install", "write the helper to the radar (erases radar flash first)"),
        ("inspect", "verify the installed helper and read its capacity"),
        ("dump", "dump the radar flash"),
    ):
        action = actions.add_parser(name, help=text)
        action.add_argument(
            "--execute",
            action="store_true",
            help="access the hardware; otherwise print the plan",
        )
        action.add_argument("--accept-risk", action="store_true")
        action.add_argument("--backup", type=Path)
        action.add_argument("--port")
        action.add_argument("--output", type=Path)
        action.add_argument("--dump", type=Path)
        action.add_argument("--resume", action="store_true")
        action.add_argument(
            "--application-bundle",
            type=Path,
            help="install an offline-verified application bundle or restore the original applications",
        )
        action.add_argument(
            "--image-dir", type=Path, default=ROOT / ".tools/radar-image"
        )
        action.add_argument(
            "--bridge",
            type=Path,
            default=ROOT / ".tools/esp32-ram-xmodem-bridge/bridge.elf",
        )
        action.add_argument(
            "--baud", type=int, choices=[115200, 921600], default=921600
        )
    args = parser.parse_args(argv)
    return parser, args


def main(argv=None):
    p, args = parse(argv)
    if args.action == "prepare":
        prepare_bundle(args.backup, args.output)
        return 0
    a = args
    if a.application_bundle and (a.action != "install" or not a.backup):
        p.error("--application-bundle is only for install and requires --backup")
    if a.application_bundle:
        try:
            application_source = a.backup.read_bytes()
            application_bundle = a.application_bundle.read_bytes()
            application_image = validate_application_bundle(
                application_source, application_bundle
            )
        except (OSError, ValueError) as error:
            p.error(str(error))
    if not a.execute:
        print(
            json.dumps(
                {
                    "action": a.action,
                    "hardware_access": False,
                    **(
                        {"application_bundle": application_image}
                        if a.application_bundle
                        else {}
                    ),
                    "requires": [
                        "owner backup",
                        "built radar image",
                        "built RAM bridge",
                        "FTDI with reset/bootstrap control",
                    ],
                    "warning": "Radar install erases persistent flash; interrupted-update recovery is not proven.",
                }
            )
        )
        return 0
    if not a.port or not a.backup or not a.output:
        p.error("--execute requires --port, --backup, --output")
    if a.action == "install" and not a.accept_risk:
        p.error("install requires --accept-risk")
    if a.action == "dump" and not a.dump:
        p.error("dump requires --dump")
    if a.resume and a.action != "dump":
        p.error("--resume is only for dumps")
    if not a.output.resolve().is_relative_to(ROOT / ".tools"):
        p.error("output must be under ignored .tools/")
    if a.dump and not a.dump.resolve().is_relative_to(ROOT / ".tools"):
        p.error("dump must be under ignored .tools/")
    if a.application_bundle:
        source, bundle = application_source, application_bundle
        bundle_sha256 = application_image["sha256"]
    else:
        source = a.backup.read_bytes()
        validate_source(source)
        receipt = json.loads((a.image_dir / "receipt.json").read_text())
        raw, _, _ = load_wrapper(
            a.image_dir / "wrapper",
            receipt["wrapper_sha256"],
            receipt["wrapper_manifest_sha256"],
        )
        bundle = (a.image_dir / "monitor.bin").read_bytes()
        if hashlib.sha256(bundle).hexdigest() != BUNDLE_SHA:
            raise ValueError("Unsupported monitor bundle")
        bundle_sha256 = inspect(bundle)["sha256"]
    source_digest = hashlib.sha256(source).hexdigest()

    def guard():
        if hashlib.sha256(a.backup.read_bytes()).hexdigest() != source_digest:
            raise ValueError("Backup changed")
        return {"backup_sha256": source_digest, "bundle_sha256": bundle_sha256}

    def exchange(lines):
        if a.action == "install":
            return update_exchange(lines, bundle)
        monitor = Monitor(lines)
        if monitor.read(0x38000, 128) != raw[:128]:
            raise ValueError("Installed monitor code does not match build")
        if a.action == "dump":
            return {"success": True, "dump": monitor.dump(a.dump, resume=a.resume)}
        return {
            "success": True,
            "code_prefix_verified": True,
            "metadata": monitor.capacity(),
        }

    result = bridge.run(
        a.port,
        a.bridge,
        a.output,
        guard=guard,
        exchange=exchange,
        radar_flash_write_requested=a.action == "install",
        resume_on_error=a.action != "install",
        baud=a.baud,
    )
    print(
        json.dumps(
            {
                "success": result["success"],
                "errors": result["errors"],
                "receipt": str(a.output),
            }
        )
    )
    return (
        0
        if result["success"]
        and result.get("exchange", {}).get("success", a.action == "install")
        else 1
    )


if __name__ == "__main__":
    sys.exit(main())
