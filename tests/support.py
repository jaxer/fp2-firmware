"""Shared helpers for tests that compile firmware sources on the host."""

import importlib.util
import os
from pathlib import Path
import shutil
import subprocess

import pytest

from tools.build.build import prefix
from tools.build.fetch_radar_gtrack import DEFAULT_OUTPUT, DIGESTS, LIBRARY_PATH
from tools.build.source_paths import FirmwareSources

ROOT = Path(__file__).resolve().parents[1]
FW = FirmwareSources(ROOT)
COMPONENT = ROOT / "esp32/components/fp2"

CC = os.environ.get("CC", "cc")
CXX = os.environ.get("CXX", "c++")
C_FLAGS = [
    "-std=c11",
    "-O2",
    "-ffp-contract=off",
    "-Wall",
    "-Wextra",
    "-Werror",
    "-pedantic",
]
CXX_FLAGS = [
    "-std=c++17",
    "-Wall",
    "-Wextra",
    "-Werror",
    "-fsanitize=address,undefined",
    "-fno-omit-frame-pointer",
]


def firmware(*names):
    """Paths of firmware sources given by logical name, without the .c suffix."""
    return [str(FW[name + ".c"]) for name in names]


def compile_c(output, *arguments, flags=C_FLAGS):
    """Compile and link host C; relative paths resolve against the repository root."""
    subprocess.run(
        [
            CC,
            *flags,
            *FW.include_flags(),
            *map(str, arguments),
            "-lm",
            "-o",
            str(output),
        ],
        cwd=ROOT,
        check=True,
    )
    return output


def run_c(directory, name, *arguments, flags=C_FLAGS):
    """Compile a host C program into `directory` and run it; assertions abort it."""
    program = compile_c(Path(directory) / name, *arguments, flags=flags)
    return subprocess.run(
        [str(program)], check=True, capture_output=True, text=True
    ).stdout


def arm_prefix():
    """Prefix of the Arm GNU toolchain, or skip the test when it is not installed."""
    found = prefix("arm")
    if not shutil.which(found + "gcc"):
        pytest.skip("needs the Arm GNU toolchain: python project.py toolchains acquire")
    return found


def require_unicorn():
    if importlib.util.find_spec("unicorn") is None:
        pytest.skip(
            "needs the unicorn Python package: pip install -r sim/requirements.txt"
        )


def require_gtrack():
    """Skip unless the pinned TI GTRACK sources used by the sleep application are present."""
    if not all((DEFAULT_OUTPUT / LIBRARY_PATH / name).is_file() for name in DIGESTS):
        pytest.skip(
            "needs the pinned TI GTRACK sources: python project.py toolchains acquire"
        )
