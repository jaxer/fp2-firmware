"""Existing package producers, normalized image identities, no device access."""

from pathlib import Path
import hashlib
import json

ROOT = Path(__file__).resolve().parents[2]
from tools.release.inspect_radar_bundle import inspect
from tools.release.inspect_radar_package import rprc, mstr
from tools.release.pack_radar_image import (
    MSS,
    BSS,
    DSS,
    captured_bss,
    elf_to_rprc,
    pack_mstr,
)
from tools.release.pack_radar_firmware import pack as pack_firmware
from tools.release.pack_radar_release import pack_release
from tools.release.radar_layout import PACKAGE_OFFSETS
from tools.release.stage_radar_application import (
    replace_applications,
    PUBLIC_VENDOR_BUNDLE_SHA256,
)
from tools.release.radar_layout import SUPPORTED_BUNDLE_SHA256

APPS = ("normal", "fall", "sleep")


def sha(data):
    return hashlib.sha256(data).hexdigest()


def rprc_identity(data):
    info = rprc(data, 0, len(data))
    return dict(
        entrypoint=info["entrypoint"],
        loads=[
            dict(address=s["load_address"], size=s["size"], sha256=s["sha256"])
            for s in info["sections"]
        ],
    )


def describe(data, kind):
    result = dict(kind=kind, size=len(data), sha256=sha(data))
    if kind == "rprc":
        result.update(rprc_identity(data))
    elif kind == "mstr":
        info = mstr(data, 0)
        result["members"] = [
            dict(
                core=m["core_magic"],
                sha256=m["sha256"],
                **rprc_identity(
                    data[m["offset_in_package"] : m["offset_in_package"] + m["size"]]
                ),
            )
            for m in info["images"]
        ]
    return result


def _package(build, vendor_path, output, generation=1, bank="a"):
    stock = Path(vendor_path).read_bytes()
    if inspect(stock)["sha256"] not in (
        SUPPORTED_BUNDLE_SHA256,
        PUBLIC_VENDOR_BUNDLE_SHA256,
    ):
        raise ValueError(
            "unsupported vendor bundle; use the existing verified owner/public bundle"
        )
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    artifacts = {}

    def put(name, data, kind):
        (output / name).write_bytes(data)
        artifacts[name] = describe(data, kind)
        return data

    build = Path(build)
    loader = build / "loader" / "stage.elf"
    image = put("loader.rprc", elf_to_rprc(loader.read_bytes(), MSS), "rprc")
    loader_package = put("loader.mstr", pack_mstr([(MSS, image)]), "mstr")
    radio = put("radarss.rprc", captured_bss(stock, PACKAGE_OFFSETS[1]), "rprc")
    packages = []
    for app in APPS:
        mss = build / ("mss-" + app) / "mss.elf"
        dss = build / ("dss-" + app) / "dss.out"
        arm = put(app + ".mss.rprc", elf_to_rprc(mss.read_bytes(), MSS), "rprc")
        dsp = put(app + ".dss.rprc", elf_to_rprc(dss.read_bytes(), DSS), "rprc")
        packages.append(
            put(
                app + ".mstr", pack_mstr([(MSS, arm), (BSS, radio), (DSS, dsp)]), "mstr"
            )
        )
    bundle = put(
        "applications.bundle", replace_applications(stock, *packages), "bundle"
    )
    release = pack_release(bundle, bank, generation)
    put("bank.bin", release.payload, "release")
    put("arm-record.bin", release.arm, "journal-arm")
    firmware = put(
        "radar-firmware.bin",
        pack_firmware(bytes(release.payload), loader_package, radio),
        "radar-firmware",
    )
    print(f"radar-firmware.bin: {len(firmware)} bytes (bank.bin {len(release.payload)})")
    return dict(
        version=1,
        generation=generation,
        bank=bank,
        inputs=dict(vendor_bundle_sha256=sha(stock), person_model=None),
        artifacts=artifacts,
    )


def package(build, vendor_path, output, generation=1, bank="a"):
    from .build import locked

    with locked(output):
        (Path(output) / "identity.json").unlink(missing_ok=True)
        return _package(build, vendor_path, output, generation, bank)


def validate_identity(manifest):
    expected = {
        "loader.rprc",
        "loader.mstr",
        "radarss.rprc",
        "applications.bundle",
        "bank.bin",
        "arm-record.bin",
        "radar-firmware.bin",
    }
    expected.update(
        app + suffix for app in APPS for suffix in (".mss.rprc", ".dss.rprc", ".mstr")
    )
    if set(manifest.get("artifacts", {})) != expected:
        raise ValueError("identity must contain all 16 shipped artifacts")


def compare(before, after):
    """Image bytes and ordered entry/load contract are the loader-install gate."""
    if before.get("version") != 1 or after.get("version") != 1:
        raise ValueError("unsupported identity manifest version")
    differences = []
    if (before["generation"], before["bank"]) != (after["generation"], after["bank"]):
        differences.append("release generation/bank")
    for name in sorted(before["artifacts"].keys() | after["artifacts"].keys()):
        if before["artifacts"].get(name) != after["artifacts"].get(name):
            differences.append(name)
    return differences


def save(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, sort_keys=True) + "\n")
