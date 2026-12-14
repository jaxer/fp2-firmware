"""Build the released files: radar firmware, the generic ESP32 image that embeds it, and the
update manifest. The same command runs in the GitHub release workflow and locally."""

from pathlib import Path
import argparse
import hashlib
import json
import os
import shutil
import subprocess
import sys
import urllib.request

from tools.build.repository import ROOT
from tools.release.stage_radar_application import PUBLIC_VENDOR_BUNDLE_SHA256

# The factory radar OTA bundle (radio firmware and factory applications), published by the
# community and pinned by digest; the build takes only what it verifies.
VENDOR_BUNDLE_URL = (
    "https://raw.githubusercontent.com/JameZUK/esphome_fp2_ng/"
    "main/backup/radar_firmware.bin"
)
REPOSITORY = "jaxer/fp2-firmware"
ESPHOME = "esphome==2026.8.2"


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def vendor_bundle(path):
    path = Path(path)
    if not path.is_file():
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_suffix(".download")
        urllib.request.urlretrieve(VENDOR_BUNDLE_URL, temporary)
        temporary.rename(path)
    if sha256(path) != PUBLIC_VENDOR_BUNDLE_SHA256:
        raise SystemExit(f"{path}: not the pinned public vendor bundle")
    return path


def manifest(version, image, repository):
    md5 = hashlib.md5(image.read_bytes()).hexdigest()
    return {
        "name": "FP2 open firmware",
        "version": version,
        "home_assistant_domain": "esphome",
        "new_install_prompt_erase": False,
        "builds": [
            {
                "chipFamily": "ESP32",
                "ota": {
                    "path": image.name,
                    "md5": md5,
                    "summary": f"FP2 open firmware {version}",
                    "release_url": f"https://github.com/{repository}/releases/tag/v{version}",
                },
            }
        ],
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--version", required=True, help="release version, e.g. 0.3.0")
    parser.add_argument("--output", type=Path, default=ROOT / "dist")
    parser.add_argument("--repository", default=REPOSITORY)
    parser.add_argument("--vendor-bundle", type=Path, default=ROOT / ".tools/vendor/stock.bundle")
    parser.add_argument("--work", type=Path, default=ROOT / ".tools/release")
    parser.add_argument("--allow-dirty", action="store_true")
    args = parser.parse_args(argv)
    output = args.output.resolve()
    work = args.work.resolve()
    if output.exists() and any(output.iterdir()):
        raise SystemExit(f"{output} must be empty")
    if work.exists():
        shutil.rmtree(work)
    work.parent.mkdir(parents=True, exist_ok=True)
    bundle = vendor_bundle(args.vendor_bundle)
    python = sys.executable
    subprocess.run(
        [
            python, "project.py", "identity",
            *(["--allow-dirty"] if args.allow_dirty else []),
            "--vendor-bundle", str(bundle),
            "--build-dir", str(work.relative_to(ROOT)),
            "--output", str(work.relative_to(ROOT)) + ".json",
        ],
        cwd=ROOT, check=True,
    )
    radar = work / "package/radar-firmware.bin"
    url = f"https://github.com/{args.repository}/releases/latest/download/manifest.json"
    subprocess.run(
        [
            python, "project.py", "esp32", "build", "--",
            "--release", "--radar-firmware", str(radar),
            "--version", args.version, "--manifest-url", url,
        ],
        cwd=ROOT, check=True, stdin=subprocess.DEVNULL,
    )
    from tools.build.locations import esp32_app

    built = esp32_app("release")
    output.mkdir(parents=True, exist_ok=True)
    image = output / "fp2-esp32.bin"
    shutil.copyfile(built, image)
    shutil.copyfile(radar, output / "radar-firmware.bin")
    shutil.copyfile(built.parent / "manifest.json", output / "fp2-esp32.build.json")
    shutil.copyfile(work.with_suffix(".json"), output / "radar-identity.json")
    (output / "manifest.json").write_text(
        json.dumps(manifest(args.version, image, args.repository), indent=2) + "\n"
    )
    sums = "".join(
        f"{sha256(path)}  {path.name}\n" for path in sorted(output.iterdir()) if path.is_file()
    )
    (output / "SHA256SUMS").write_text(sums)
    print(sums, end="")
    return 0


if __name__ == "__main__":
    os.chdir(ROOT)
    raise SystemExit(main())
