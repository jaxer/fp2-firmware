"""Locate the ESPHome-installed Xtensa toolchain and build the RAM bridge."""

import argparse
import importlib.util
from pathlib import Path

from tools.build.toolchain import xtensa_tool
from tools.build.repository import ROOT


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output", type=Path, default=ROOT / ".tools/esp32-ram-xmodem-bridge"
    )
    args = parser.parse_args(argv)
    compiler = xtensa_tool("gcc")
    spec = importlib.util.spec_from_file_location(
        "bridge_builder", ROOT / "esp32/bridge/build.py"
    )
    builder = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(builder)
    receipt = builder.build(args.output, compiler.parent.resolve())
    print("Built RAM bridge:", receipt["elf_sha256"])


if __name__ == "__main__":
    main()
