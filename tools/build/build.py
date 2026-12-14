"""Execute ordered command manifests; keep compiler policy out of the CLI."""

import contextlib
import hashlib
import fcntl
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import time
import tempfile

ROOT = Path(__file__).resolve().parents[2]
from .source_paths import FirmwareSources

SOURCES = FirmwareSources(ROOT)
COMMANDS = json.loads((ROOT / "tools/build/commands.json").read_text())
TI = json.loads((ROOT / "tools/build/ti.json").read_text())
CONTAINER = (
    "debian@sha256:e67eeead736ff7bbe258ef088bff683635c561b1fcfefad0806c1df4ab49ce0e"
)
DEFAULTS = json.loads((ROOT / "tools/build/defaults.json").read_text())


def run(command, *, cwd=ROOT, env=None):
    print("+ " + shlex.join(map(str, command)), flush=True)
    started = time.monotonic()
    subprocess.run(list(map(str, command)), cwd=cwd, env=env, check=True)
    return time.monotonic() - started


@contextlib.contextmanager
def locked(directory):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    with (directory / ".build.lock").open("w") as stream:
        try:
            fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise ValueError(f"build already in progress: {directory}") from None
        yield


def prefix(name):
    supplied = os.environ.get("ARM_PREFIX" if name == "arm" else "DSS_PREFIX")
    if supplied:
        return supplied
    if name == "arm":
        installed = ROOT / ".tools/toolchains/arm/bin/arm-none-eabi-"
        if Path(str(installed) + "gcc").is_file():
            return str(installed)
    else:
        installed = ROOT / ".tools/dss-toolchain/prefix/bin/tic6x-none-elf-"
        if Path(str(installed) + "gcc").is_file():
            return str(installed)
    return "arm-none-eabi-" if name == "arm" else "tic6x-none-elf-"


def default_output(kind, app, compiler):
    suffix = "" if app == "normal" else "-" + app
    return Path(".tools") / (
        {
            "loader": "radar-bootloader",
            "loader-core": "radar-bootloader",
            "radar-library": "radar-library",
        }.get(
            kind,
            "radar-"
            + kind
            + ("-ti" if kind == "dss" and compiler == "ti" else "")
            + suffix,
        )
    )


def expand(command, values):
    result = []
    for token in command:
        if (
            token.startswith("{")
            and token.endswith("}")
            and token[1:-1] in values
            and isinstance(values[token[1:-1]], list)
        ):
            result.extend(values[token[1:-1]])
        else:
            result.append(token.format(**values))
    return result


def gcc(
    kind,
    app,
    output,
    *,
    cflags=None,
    entry=None,
    extra=None,
    model=None,
    gtrack=".tools/radar-gtrack",
    arm=None,
    c6x=None,
    layout=None,
    emulate=False,
):
    key = kind + ("/" + app if kind in ("mss", "dss-gcc") else "")
    core = kind.split("-")[0]
    defaults = DEFAULTS.get(key, {})
    flags = (
        shlex.split(cflags)
        if cflags is not None
        else [v.format(gtrack=gtrack) for v in defaults.get("cflags", [])]
    )
    capture = []
    if any(v in flags for v in ("-DFP2_RADAR_CAPTURE", "-DFP2_RADAR_CAPTURE=1")):
        capture = (
            [SOURCES.relative("dss_capture.c")]
            if core == "dss"
            else [
                SOURCES.relative("mss_capture.c"),
                SOURCES.relative("radar_capture_store.c"),
                SOURCES.relative("mss_flight.c"),
            ]
        )
    extra_files = (
        shlex.split(extra)
        if extra is not None
        else [v.format(out=output) for v in defaults.get("extra", [])]
    )
    values = dict(
        arm=arm or prefix("arm"),
        c6x=c6x or prefix("c6x"),
        out=str(output),
        cflags=flags,
        gtrack=gtrack,
        entry=entry or defaults.get("entry", ""),
        extra=extra_files,
        capture=capture,
        radar_includes=SOURCES.include_flags(relative=True),
        model=['-DFP2_RADAR_PERSON_MODEL_FILE="' + model + '"'] if model else [],
    )
    if kind == "mss" and app == "sleep":
        run(
            [
                "python3",
                "-m",
                "tools.build.fetch_radar_gtrack",
                "--output",
                gtrack,
                "--check",
            ]
        )
    for command in COMMANDS[key]:
        argv = expand(command, values)
        if layout and kind == "dss-gcc":
            argv = [
                v.replace("radar/platform/iwr6843/dss/dss.ld", layout) for v in argv
            ]
        if emulate:
            if kind != "dss-gcc" or cflags is not None or extra is not None or layout:
                raise ValueError(
                    "emulation uses its explicit compiler/layout policy without overrides"
                )
            gnu_emulation(argv, app, output, c6x or prefix("c6x"))
        else:
            run(argv)
    if kind == "loader":
        run(
            [
                "python3",
                "-m",
                "tools.release.pack_radar_image",
                "--mss-elf",
                output / "stage.elf",
                "--output",
                output / "stage.mstr",
            ]
        )


def gnu_emulation(argv, app, output, compiler):
    """Use the ordered GNU source list with a bounded emulation-only policy."""
    spec = DEFAULTS["dss-emulation"]
    source = Path(
        os.environ.get(
            "FP2_C6X_GCC_SOURCE",
            str(
                Path(shutil.which(compiler + "gcc") or compiler).resolve().parents[2]
                / spec["gcc_source"]
            ),
        )
    )
    runtime = source / spec["runtime"]
    if (
        not runtime.is_file()
        or hashlib.sha256(runtime.read_bytes()).hexdigest() != spec["runtime_sha256"]
    ):
        raise ValueError(
            "GNU emulation needs pinned GCC 15.2 runtime source; project.py toolchains acquire --c6x or set FP2_C6X_GCC_SOURCE"
        )
    runtime_obj = output / "emulation-runtime.o"
    run(
        [
            argv[0],
            "-march=c674x",
            "-mlittle-endian",
            *["-D" + v for v in spec["runtime_defines"]],
            "-c",
            runtime,
            "-o",
            runtime_obj,
        ]
    )
    command = [v for v in argv if not v.startswith(("-O", "-Wl,"))]
    command[1:1] = spec["cflags"]
    script = SOURCES.relative(
        "dss_sleep_emulation.ld" if app == "sleep" else "dss_emulation.ld"
    )
    additions = [
        "-Wl,--gc-sections,-T," + script,
        "-Wl,-Map," + str(output / "emulation.map"),
        str(runtime_obj),
    ]
    if SOURCES.relative("dss_runtime.c") not in command:
        additions.append(SOURCES.relative("dss_runtime.c"))
    command[command.index("-o") : command.index("-o")] = additions
    run(command)
    symbols = subprocess.check_output(
        [compiler + "nm", "-P", output / "dss.elf"], text=True
    )
    addresses = {
        r[0]: int(r[2], 16)
        for row in symbols.splitlines()
        if len(r := row.split()) >= 3
    }
    margin = addresses["__dss_stack_bottom"] - addresses["__dss_bss_end"]
    if margin < 0:
        raise ValueError("GNU emulation data overlaps the reserved 4-KiB stack")
    print(
        f"GNU {app} emulation stack margin: {margin} bytes (0x{margin:x})", flush=True
    )


def ti(app, output, *, report=None, flags=(), layout=None):
    spec = TI[app]
    cgt = Path(
        os.environ.get("FP2_TI_CGT", ROOT / ".tools/ti-cgt/ti-cgt-c6000_8.3.13")
    ).resolve()
    if not (cgt / "bin/cl6x").is_file():
        raise ValueError(
            "TI 8.3.13 is missing; run project.py toolchains verify/acquire"
        )
    output = output.resolve()
    relative = output.relative_to(ROOT)  # container writes stay in this worktree
    common, cold, hot = spec["common"], list(spec["cold"]), spec["hot"]
    order = list(spec["link"])
    if any(v in flags for v in ("-DFP2_RADAR_CAPTURE", "-DFP2_RADAR_CAPTURE=1")):
        if app != "normal":
            raise ValueError("capture supports normal only")
        cold.append("dss_capture.c")
        order.append("dss_capture.c")
    # Resolve logical names through the explicit catalog. Object names, tiers
    # and link sequence are unchanged; header roots follow physical locations.
    script = ["set -eu", "out=" + shlex.quote("/r/" + str(relative)), "cd /r"]
    compile_flags = []
    for value in spec["compile_flags"]:
        compile_flags.extend(
            ["-I/r/" + p for p in SOURCES.include_directories()]
            if value == "-I."
            else [value.format(out="/r/" + str(relative))]
        )
    base = ["cl6x", *compile_flags, *spec["flags"], *flags]
    source_path = lambda name: "/r/" + SOURCES.relative(Path(name).name)
    if report and report != "all":
        speed = (
            os.environ.get("COLD_SPEED", "0")
            if Path(report).name in common + cold
            else "4"
        )
        script.append(
            shlex.join(
                [
                    *base,
                    "--opt_for_speed=" + speed,
                    "-k",
                    "-mw",
                    "--asm_directory=/r/" + str(relative),
                    "-c",
                    source_path(report),
                ]
            )
        )
    else:
        for file in common + cold + hot:
            speed = os.environ.get("COLD_SPEED", "0") if file in common + cold else "4"
            listing = (
                ["-k", "-mw", "--asm_directory=/r/" + str(relative)]
                if report == "all" and file.endswith(".c")
                else []
            )
            log = shlex.quote("/r/" + str(relative) + "/compile.log")
            script.append(
                "if ! "
                + shlex.join(
                    [
                        *base,
                        "--opt_for_speed=" + speed,
                        *listing,
                        "-c",
                        source_path(file),
                    ]
                )
                + " > "
                + log
                + " 2>&1; then cat "
                + log
                + "; exit 1; fi"
            )
        script += [
            'cd "$out"',
            "rm -f dss.out",
            shlex.join(
                [
                    "cl6x",
                    *spec["link_flags"],
                    "/r/"
                    + (layout or os.environ.get("FP2_DSS_LAYOUT") or spec["layout"]),
                    *[Path(f).stem + ".obj" for f in order],
                    *spec["libraries"],
                    "-o",
                    "dss.out",
                    "-m",
                    "dss.map",
                ]
            ),
            'grep -E "^  L2 |^  L3 |^  HSRAM " dss.map',
        ]
    (output / "build.sh").write_text(chr(10).join(script) + chr(10))
    run(
        [
            os.environ.get(
                "DOCKER", shutil.which("docker") or str(Path.home() / ".rd/bin/docker")
            ),
            "run",
            "--rm",
            "--platform",
            "linux/amd64",
            "-v",
            str(ROOT) + ":/r",
            "-v",
            str(cgt) + ":/ti:ro",
            "-w",
            "/r",
            "-e",
            "PATH=/ti/bin:/usr/bin:/bin",
            CONTAINER,
            "sh",
            "-e",
            "/r/" + str(relative) + "/build.sh",
        ]
    )


def build(kind, app="normal", compiler="ti", output=None, **options):
    if kind == "all":
        base = Path(output or ".tools/project")
        build("loader", output=base / "loader")
        for application in ("normal", "fall", "sleep"):
            build("mss", application, "gcc", base / ("mss-" + application))
            build("dss", application, "ti", base / ("dss-" + application))
        return
    output = Path(output or default_output(kind, app, compiler))
    output = output if output.is_absolute() else ROOT / output
    allowed = output.resolve().is_relative_to(ROOT / ".tools")
    if compiler != "ti" or kind != "dss":
        allowed |= output.resolve().is_relative_to(
            Path(tempfile.gettempdir()).resolve()
        )
    if not allowed:
        raise ValueError(
            "output must be worktree .tools/ (or a caller-owned GNU temporary directory)"
        )
    with locked(output):
        # Keep other cores in a shared caller-owned fixture directory intact.
        owned = {
            "loader": ("stage.elf", "stage.mstr"),
            "mss": ("mss.elf",),
            "dss": (("dss.out",) if compiler == "ti" else ("dss.elf",)),
            "loader-core": ("stage.o",),
            "radar-library": ("libfp2-radar.a",),
        }.get(kind, ())
        if not (options.get("report") and options["report"] != "all"):
            for name in owned:
                (output / name).unlink(missing_ok=True)
        if kind == "dss" and compiler == "ti":
            ti(
                app,
                output,
                **{
                    k: v
                    for k, v in options.items()
                    if k in ("report", "flags", "layout") and v is not None
                },
            )
        else:
            gcc(
                "dss-gcc" if kind == "dss" else kind,
                app,
                output,
                **{
                    k: v
                    for k, v in options.items()
                    if k not in ("report", "flags") and v is not None
                },
            )
