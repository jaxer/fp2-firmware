"""Credential-free ESPHome compile and link of the product profiles. Never produces a flashable image."""

from __future__ import annotations
import argparse
import ast
import fcntl
import hashlib
import importlib.util
import json
import os
from pathlib import Path, PurePosixPath
import re
import shutil
import struct
import subprocess
import sys
import zlib

ROOT = Path(__file__).resolve().parents[2]
INSTALL = ROOT / ".tools/esp32-compile"
FIXTURES = ROOT / "tools/build/esp32_compile"
ESPHOME = "2026.8.2"
PROFILE_ROOT = PurePosixPath("esp32/profiles")
COMPONENT_ROOT = PurePosixPath("esp32/components/fp2")
# Every external component the profiles name (`components: [fp2, fp2_onboarding]`).
COMPONENT_ROOTS = (COMPONENT_ROOT, PurePosixPath("esp32/components/fp2_onboarding"))
IDF = "5.5.5"  # Product recommendation resolved by the pinned ESPHome release.
SECRET = re.compile(r"!secret\s+([A-Za-z0-9_]+)")
INCLUDE = re.compile(r"!include\s+([^\s#]+)")


def public_path(name):
    path = PurePosixPath(name)
    if path.is_absolute() or ".." in path.parts or "secret" in path.name.lower():
        raise ValueError("compile check refuses private or escaping inputs")
    return path


def read(name):
    public_path(name)
    local = ROOT / name
    if local.is_symlink():
        raise ValueError("compile check refuses symlink inputs")
    return local.read_bytes()


def files(prefix):
    return [
        p.relative_to(ROOT).as_posix()
        for p in (ROOT / prefix).rglob("*")
        if p.is_file()
        and p.suffix in (".h", ".cpp", ".py", ".json")
        and "__pycache__" not in p.parts
    ]


def substitute(text, placeholders):
    def replacement(match):
        if match[1] not in placeholders:
            raise ValueError("no public placeholder for " + match[1])
        return json.dumps(placeholders[match[1]])

    result = SECRET.sub(replacement, text)
    if "!secret" in result:
        raise ValueError("unsupported secret syntax")
    return result


def require_product_pin():
    product = ast.parse(read("tools/build/build_firmware.py").decode())
    versions = [
        ast.literal_eval(node.value)
        for node in product.body
        if isinstance(node, ast.Assign)
        and any(isinstance(t, ast.Name) and t.id == "VERSION" for t in node.targets)
    ]
    if versions != [ESPHOME]:
        raise ValueError("product ESPHome pin changed; review check and framework pins")


def synthetic_radar_firmware():
    """A tiny valid radar firmware container (format 1) so the update code is always compiled."""
    blobs = [bytes(range(256)) * 2, b"\x5a" * 600]
    table_end = 32 + 12 * 3
    segments = [(0x10, table_end, 512), (0x400, table_end + 512, 600), (0x800, table_end, 300)]
    payload = b"".join(struct.pack("<III", *segment) for segment in segments) + b"".join(blobs)
    header = struct.pack(
        "<4sHHIIIIII", b"FP2F", 1, len(segments), 1000, 0x1000, table_end, 512,
        zlib.crc32(payload), 0,
    )
    return header + payload


def prepare(output, profile):
    # Only public, allowlisted product files are copied; never copy firmware/.
    output.mkdir(parents=True, exist_ok=True)
    marker = output / "NEVER_FLASH"
    if any(output.iterdir()) and not marker.exists():
        raise ValueError("output is not an owned compile-check directory")
    marker.write_text(
        "Compile/link check with PUBLIC dummy credentials. NEVER FLASH.\n"
    )
    stage = output / "source"
    if stage.exists():
        shutil.rmtree(stage)
    profiles = stage / PROFILE_ROOT
    profiles.mkdir(parents=True)
    placeholders = json.loads((FIXTURES / "placeholders.json").read_text())
    pending = ["fp2-normal.yaml" if profile == "normal" else "fp2-radar-recovery.yaml"]
    visited = set()
    digests = {}
    while pending:
        name = pending.pop()
        if name in visited:
            continue
        if not re.fullmatch(r"fp2-[a-z-]+\.yaml", name):
            raise ValueError("unsupported profile include: " + name)
        original = read(str(PROFILE_ROOT / name))
        digests[name] = hashlib.sha256(original).hexdigest()
        text = substitute(original.decode(), placeholders)
        pending.extend(INCLUDE.findall(text))
        (profiles / name).write_text(text)
        visited.add(name)
    (profiles / "factory-partitions.csv").write_bytes(
        read(str(PROFILE_ROOT / "factory-partitions.csv"))
    )
    for root in COMPONENT_ROOTS:
        for name in files(str(root)):
            if Path(name).suffix not in (".py", ".h", ".cpp"):
                continue
            target = stage / name
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(read(name))
        assert (stage / root).is_dir()
    for name in files("contracts"):
        if Path(name).suffix != ".h" and name != "contracts/esp32_headers.json":
            continue
        target = stage / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(read(name))
    guards = stage / "guards"
    guards.mkdir()
    for name in ("storage_guard.py", "ota_policy.py"):
        (guards / name).write_bytes(read("tools/build/" + name))
    wrapper = (
        (FIXTURES / "check.yaml")
        .read_text()
        .replace(
            "__PROFILE__",
            "fp2-normal.yaml" if profile == "normal" else "fp2-radar-recovery.yaml",
        )
    )
    wrapper = wrapper.replace("__BUILD_PATH__", json.dumps(str(output / "build")))
    if profile == "recovery":
        (output / "radar-firmware.bin").write_bytes(synthetic_radar_firmware())
    config = profiles / "NEVER-FLASH.yaml"
    config.write_text(wrapper)
    return config, digests


def environment():
    env = dict(os.environ)
    for key in ("IDF_PATH", "IDF_TOOLS_PATH", "ESPHOME_IS_HA_ADDON", "PYTHONPATH"):
        env.pop(key, None)
    env.update(
        ESPHOME_ESP_IDF_PREFIX=str(INSTALL / "idf"),
        ESPHOME_DATA_DIR=str(INSTALL / "data"),
        PLATFORMIO_CORE_DIR=str(INSTALL / "platformio"),
        PIP_CACHE_DIR=str(INSTALL / "pip-cache"),
        PIP_CONFIG_FILE=os.devnull,
        UV_CACHE_DIR=str(INSTALL / "uv-cache"),
        UV_PYTHON_INSTALL_DIR=str(INSTALL / "python"),
        IDF_COMPONENT_CACHE_PATH=str(INSTALL / "components-cache"),
        CCACHE_DIR=str(INSTALL / "ccache"),
        XDG_CACHE_HOME=str(INSTALL / "cache"),
        PYTHONNOUSERSITE="1",
        PIP_DISABLE_PIP_VERSION_CHECK="1",
    )
    return env


def provision():
    python = INSTALL / "venv/bin/python"
    env = environment()
    if not python.exists():
        subprocess.run(
            [sys.executable, "-m", "venv", str(python.parent.parent)], check=True
        )
    version = subprocess.run(
        [
            python,
            "-c",
            'import importlib.metadata; print(importlib.metadata.version("esphome"))',
        ],
        capture_output=True,
        text=True,
    )
    if version.returncode or version.stdout.strip() != ESPHOME:
        subprocess.run(
            [python, "-m", "pip", "install", "esphome==" + ESPHOME], env=env, check=True
        )
    return python, env


def elf_sections(path):
    data = path.read_bytes()
    header = struct.unpack_from("<16sHHIIIIIHHHHHH", data)
    if data[:7] != b"\x7fELF\x01\x01\x01":
        raise ValueError("expected ELF32 little endian")
    offset, stride, count, strings = header[6], header[11], header[12], header[13]
    rows = [struct.unpack_from("<10I", data, offset + i * stride) for i in range(count)]
    table = rows[strings]
    names = data[table[4] : table[4] + table[5]]
    return {names[r[0] :].split(b"\0", 1)[0].decode(): r[5] for r in rows if r[2] & 2}


def discard_images(build):
    for path in build.rglob("*.bin"):
        path.unlink()


def load_module(path):
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def worker(output, profile):
    if (
        not output.is_relative_to(INSTALL / "runs")
        or not (output / "NEVER_FLASH").is_file()
    ):
        raise ValueError("worker requires an owned compile-check output")

    def no_secrets(event, args):
        if event == "open" and isinstance(args[0], (str, bytes, os.PathLike)):
            if Path(os.fsdecode(args[0])).name == "secrets.yaml":
                raise RuntimeError("compile-only check refuses secrets.yaml access")

    sys.addaudithook(no_secrets)
    from esphome import __main__ as cli, const
    from esphome.core import CORE

    if const.__version__ != ESPHOME:
        raise ValueError("wrong ESPHome version")
    guard = load_module(output / "source/guards/storage_guard.py")
    policy = load_module(output / "source/guards/ota_policy.py")
    patch, STUB, HAL_CALL, HAL_REPLACEMENT = (
        guard.patch,
        guard.STUB,
        guard.HAL_CALL,
        guard.HAL_REPLACEMENT,
    )
    WEB_OTA_CALL, WEB_OTA_REPLACEMENT = guard.WEB_OTA_CALL, guard.WEB_OTA_REPLACEMENT
    audit_ota_main, audit_ota_defines = policy.audit_ota_main, policy.audit_ota_defines
    original = cli.compile_program

    def guarded(args, config):
        if str(config["esp32"]["framework"]["version"]) != IDF:
            raise ValueError("product framework resolution changed; review check pin")
        project = Path(CORE.build_path).resolve()
        if project != output / "build":
            raise ValueError("unexpected build destination")
        patch(project)
        audit_ota_main("normal", (project / "src/main.cpp").read_text(), release=False)
        result = original(args, config)
        if result:
            return result
        defines = (project / "src/esphome/core/defines.h").read_text()
        audit_ota_defines("normal", defines)
        if ("#define USE_FP2_RADAR_RECOVERY" in defines) != (profile == "recovery"):
            raise ValueError("wrong recovery options")
        if ("#define USE_FP2_RADAR_FIRMWARE" in defines) != (profile == "recovery"):
            raise ValueError("wrong radar firmware options")
        if (
            project / "src/esphome/components/esp32/preferences.cpp"
        ).read_text() != STUB:
            raise ValueError("preferences guard missing")
        hal = (project / "src/esphome/components/esp32/hal.cpp").read_text()
        if HAL_CALL in hal or HAL_REPLACEMENT not in hal:
            raise ValueError("HAL guard missing")
        web_ota = project / "src/esphome/components/web_server/ota/ota_web_server.cpp"
        if web_ota.is_file():
            web_source = web_ota.read_text()
            if WEB_OTA_CALL in web_source or WEB_OTA_REPLACEMENT not in web_source:
                raise ValueError("web OTA guard missing")
        expected = {
            p.name: p.read_bytes()
            for p in (output / "source" / COMPONENT_ROOT).iterdir()
            if p.suffix in (".cpp", ".h")
        }
        projection = output / "source/contracts/esp32_headers.json"
        if projection.is_file():
            manifest = json.loads(projection.read_text())
            if manifest["version"] != 1:
                raise ValueError("unsupported wire contract projection")
            for relative in manifest["headers"]:
                header = public_path(relative)
                if header.parts[0] != "contracts" or header.suffix != ".h":
                    raise ValueError("invalid public contract header")
                expected[header.name] = (output / "source" / header).read_bytes()
        generated = {
            p.name: p.read_bytes()
            for p in (project / "src/esphome/components/fp2").iterdir()
            if p.suffix in (".cpp", ".h")
        }
        if generated != expected:
            raise ValueError("stale or missing generated component translation units")
        for root in COMPONENT_ROOTS[1:]:
            wanted = {
                p.name: p.read_bytes()
                for p in (output / "source" / root).iterdir()
                if p.suffix in (".cpp", ".h")
            }
            built = {
                p.name: p.read_bytes()
                for p in (project / "src/esphome/components" / root.name).iterdir()
                if p.suffix in (".cpp", ".h")
            }
            if built != wanted:
                raise ValueError(
                    "stale or missing generated translation units of " + root.name
                )
        sizes = json.loads((project / "build/esp_idf_size.json").read_text())
        report = dict(
            never_flash=True,
            esphome=ESPHOME,
            esp_idf=IDF,
            profile=profile,
            image_bytes=sizes["image_size"],
            memory_types=sizes["memory_types"],
            sections=elf_sections(project / "build/firmware.elf"),
        )
        (output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
        return 0

    cli.compile_program = guarded
    try:
        return cli.run_esphome(
            [
                "esphome",
                *(
                    ["-s", "radar_firmware", str(output / "radar-firmware.bin")]
                    if profile == "recovery"
                    else []
                ),
                "compile",
                str(output / "source" / PROFILE_ROOT / "NEVER-FLASH.yaml"),
            ]
        )
    finally:
        # Do not export an OTA/factory/partition image under any result name.
        discard_images(output / "build")


def run(profile="normal", output=None):
    output = Path(output or INSTALL / "runs" / profile).resolve()
    runs = INSTALL / "runs"
    if not output.is_relative_to(runs) or output == runs:
        raise ValueError("output must be below .tools/esp32-compile/runs/")
    INSTALL.mkdir(parents=True, exist_ok=True)
    # The SDK/tool installation and generated outputs belong to this worktree.
    with (INSTALL / "compile.lock").open("w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        require_product_pin()
        _, digests = prepare(output, profile)
        python, env = provision()
        env["PATH"] = str(python.parent) + os.pathsep + env["PATH"]
        subprocess.run(
            [
                python,
                str(Path(__file__).resolve()),
                "--worker",
                str(output),
                "--profile",
                profile,
            ],
            env=env,
            check=True,
        )
        report = json.loads((output / "report.json").read_text())
        report.update(product_profile_sha256=digests)
        (output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(
        "COMPILE ONLY / NEVER FLASH:",
        report["profile"],
        "flash",
        report["image_bytes"],
        "bytes",
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--worker", type=Path, required=True)
    parser.add_argument("--profile", choices=("normal", "recovery"), default="normal")
    args = parser.parse_args()
    raise SystemExit(worker(args.worker.resolve(), args.profile))
