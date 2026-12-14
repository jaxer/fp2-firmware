#!/usr/bin/env python3
"""Build, test and package the FP2 firmware.

Only `bench`, and `radar` with --execute, talk to a device.
"""

import argparse
import json
import subprocess
import sys
from pathlib import Path

from tools.build.build import ROOT, build, prefix, run

ESPHOME = "esphome==2026.8.2"
ESP32_TOOLS = {
    "configure": "tools.device.credentials",
    "install-plan": "tools.device.install_plan",
    "bridge": "tools.build.build_bridge",
}
RADAR_TOOLS = {
    "vendor-bundle": "tools.device.vendor_bundle",
    "helper": "tools.device.radar_helper",
    "loader-overlay": "tools.device.loader_overlay",
    "upload": "tools.device.radar_upload",
}
RELEASE_TOOL = "tools.release.release_build"
CARD_ACTIONS = {
    "install": ["ci"],
    "test": ["test"],
    "build": ["run", "build"],
    "ui": ["run", "test:ui"],
}


def parse(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)

    toolchains = commands.add_parser(
        "toolchains", help="verify or download the pinned compilers"
    )
    toolchains.add_argument(
        "action", choices=["verify", "acquire"], nargs="?", default="verify"
    )
    toolchains.add_argument(
        "--ti-installer", help="TI C6000 8.3.13 Linux installer you downloaded"
    )
    toolchains.add_argument("--accept-ti-license", action="store_true")
    toolchains.add_argument(
        "--adopt-ti", help="copy an existing TI C6000 8.3.13 installation"
    )
    toolchains.add_argument(
        "--c6x", action="store_true", help="also build the optional GNU C6x compiler"
    )
    toolchains.add_argument("--jobs", type=int, default=4)

    radar = commands.add_parser("build", help="build radar firmware")
    radar.add_argument(
        "target",
        choices=[
            "all",
            "loader",
            "loader-core",
            "radar-library",
            "mss",
            "dss",
            "monitor",
        ],
    )
    radar.add_argument("--app", choices=["normal", "fall", "sleep"], default="normal")
    radar.add_argument(
        "--compiler", choices=["ti", "gcc"], help="DSS compiler; the product uses ti"
    )
    radar.add_argument(
        "--emulate",
        action="store_true",
        help="GNU DSS build for the instruction emulator",
    )
    for option in (
        "output",
        "cflags",
        "entry",
        "extra",
        "model",
        "gtrack",
        "arm",
        "c6x",
        "layout",
        "report",
    ):
        radar.add_argument("--" + option)

    for name, text in (
        ("package", "pack built cores into radar images and a release"),
        ("identity", "clean build and package, then record every image hash"),
    ):
        command = commands.add_parser(name, help=text)
        command.add_argument(
            "--vendor-bundle",
            required=True,
            help="factory radar bundle (radio firmware)",
        )
        command.add_argument("--generation", type=int, default=1)
        command.add_argument("--bank", choices=["a", "b"], default="a")
    commands.choices["package"].add_argument("--build-dir", default=".tools/project")
    commands.choices["package"].add_argument(
        "--output", default=".tools/project/package"
    )
    commands.choices["identity"].add_argument("--build-dir", default=".tools/identity")
    commands.choices["identity"].add_argument(
        "--output", required=True, help="manifest to write"
    )
    commands.choices["identity"].add_argument("--allow-dirty", action="store_true")

    release = commands.add_parser(
        "release", help="build the released radar firmware, generic ESP32 image and manifest"
    )
    release.add_argument("arguments", nargs=argparse.REMAINDER)
    compare = commands.add_parser("compare", help="compare two identity manifests")
    compare.add_argument("before")
    compare.add_argument("after")

    test = commands.add_parser("test", help="run the host test suite (pytest)")
    test.add_argument("arguments", nargs=argparse.REMAINDER)

    sim = commands.add_parser(
        "sim", help="run every simulator scenario against sim/baseline.json"
    )
    sim.add_argument("--output", default=".tools/project/sim.json")

    card = commands.add_parser(
        "card", help="install, test or build the Home Assistant card"
    )
    card.add_argument("action", choices=list(CARD_ACTIONS))

    esp32 = commands.add_parser("esp32", help="ESP32 firmware and install preparation")
    esp32.add_argument("action", choices=["build", "compile", *ESP32_TOOLS])
    esp32.add_argument(
        "--profile",
        choices=["normal", "recovery"],
        default="normal",
        help="for compile",
    )
    esp32.add_argument(
        "arguments",
        nargs=argparse.REMAINDER,
        help="passed to the action; try `esp32 ACTION --help`",
    )

    radar = commands.add_parser(
        "radar",
        help="prepare, install and upload to a unit's radar (needs the owner's backup)",
    )
    radar.add_argument("action", choices=list(RADAR_TOOLS))
    radar.add_argument(
        "arguments",
        nargs=argparse.REMAINDER,
        help="passed to the action; try `radar ACTION --help`",
    )

    from tools.bench.cli import add_parser as add_bench

    add_bench(commands)

    args, extra = parser.parse_known_args(argv)
    if args.command == "build":
        args.flags = extra[1:] if extra[:1] == ["--"] else extra
    elif args.command == "test":
        args.arguments += extra
    elif extra:
        parser.error("unrecognized arguments: " + " ".join(extra))
    return args


def build_radar(args):
    options = vars(args).copy()
    target = options.pop("target")
    options.pop("command")
    compiler = options.pop("compiler") or ("ti" if target == "dss" else "gcc")
    if target == "monitor":
        import os

        run(
            [sys.executable, "tools/monitor/extension/build.py"],
            env=dict(os.environ, ARM_PREFIX=prefix("arm")),
        )
        return
    if options["emulate"] and (target != "dss" or compiler != "gcc"):
        raise ValueError("--emulate requires build dss --compiler gcc")
    if options["flags"] and not (target == "dss" and compiler == "ti"):
        raise ValueError(
            "extra compiler flags are only passed to the TI DSS build; use --cflags for GCC"
        )
    build(target, compiler=compiler, **options)


def identity(args):
    """Build everything from a clean tree and record the hash of each image."""
    from tools.build.images import package, save
    from tools.build.toolchains import verify

    directory = (ROOT / args.build_dir).resolve()
    if directory == ROOT / ".tools" or not directory.is_relative_to(ROOT / ".tools"):
        raise ValueError("--build-dir must be below .tools/")
    if directory.exists():
        raise ValueError("--build-dir must not exist yet")
    if not args.allow_dirty and subprocess.check_output(
        ["git", "status", "--porcelain"], cwd=ROOT
    ):
        raise ValueError("identity needs a clean tree (or --allow-dirty)")
    build("all", output=directory)
    manifest = package(
        directory, args.vendor_bundle, directory / "package", args.generation, args.bank
    )
    manifest["toolchains"] = verify()
    save(args.output, manifest)
    print(f"{len(manifest['artifacts'])} artifacts recorded in {args.output}")


def compare(args):
    from tools.build.images import compare as differences, validate_identity

    manifests = [
        json.loads(Path(name).read_text()) for name in (args.before, args.after)
    ]
    for manifest in manifests:
        validate_identity(manifest)
    changed = differences(*manifests)
    for name in changed:
        print("DIFFERENT: " + name)
    if changed:
        raise SystemExit(1)
    print("IDENTICAL: all image hashes, entry points and load sections")


def simulate(output):
    from tools.build.verification import sim_gate

    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    validation = output.with_name("validation.json")
    run([sys.executable, "-m", "sim", "validate", "--output", validation])
    run([sys.executable, "-m", "sim", "suite", "--output", output])
    sim_gate(json.loads(output.read_text()))


def tool(module, arguments):
    from importlib import import_module

    arguments = arguments[1:] if arguments[:1] == ["--"] else arguments
    raise SystemExit(import_module(module).main(arguments) or 0)


def esp32(args):
    arguments = args.arguments[1:] if args.arguments[:1] == ["--"] else args.arguments
    if args.action in ESP32_TOOLS:
        tool(ESP32_TOOLS[args.action], arguments)
    elif args.action == "compile":
        from tools.build.esp32_compile import run as compile_check

        compile_check(args.profile)
    else:
        run(
            [
                "uv",
                "run",
                "--python",
                "3.13",
                "--with",
                ESPHOME,
                "python",
                "-m",
                "tools.build.build_firmware",
                *arguments,
            ]
        )


def main(argv=None):
    args = parse(argv)
    if args.command == "toolchains":
        from tools.build import toolchains

        if args.action == "verify":
            toolchains.verify()
        else:
            toolchains.acquire(args.ti_installer, args.accept_ti_license, args.adopt_ti)
            if args.c6x:
                toolchains.acquire_c6x(args.jobs)
    elif args.command == "build":
        build_radar(args)
    elif args.command == "package":
        from tools.build.images import package, save

        manifest = package(
            args.build_dir, args.vendor_bundle, args.output, args.generation, args.bank
        )
        save(Path(args.output) / "identity.json", manifest)
    elif args.command == "identity":
        identity(args)
    elif args.command == "release":
        tool(RELEASE_TOOL, args.arguments)
    elif args.command == "compare":
        compare(args)
    elif args.command == "test":
        run([sys.executable, "-m", "pytest", *args.arguments])
    elif args.command == "sim":
        simulate(args.output)
    elif args.command == "card":
        run(["npm", "--prefix", "ha-card", *CARD_ACTIONS[args.action]])
    elif args.command == "esp32":
        esp32(args)
    elif args.command == "radar":
        tool(RADAR_TOOLS[args.action], args.arguments)
    elif args.command == "bench":
        from tools.bench.cli import main as bench

        raise SystemExit(bench(args))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        print("error: " + str(error), file=sys.stderr)
        raise SystemExit(2)
