"""MSS linker script: the sleep history is not loaded and cannot overlap the capture stage."""

import struct
import subprocess

import pytest

from tests.support import ROOT, arm_prefix

LINKER_SCRIPT = "radar/platform/iwr6843/mss/mss.ld"
STARTUP = """.syntax unified
.arm
.section .vectors,"ax"
.space 60
.section .startup,"ax"
.balign 4
.global fp2_mss_reset
fp2_mss_reset: b .
"""


def load_segments(elf):
    header = struct.unpack_from("<16sHHIIIIIHHHHHH", elf)
    segments = []
    for index in range(header[10]):
        program = struct.unpack_from("<IIIIIIII", elf, header[5] + index * header[9])
        if program[0] == 1:
            segments.append((program[2:], elf[program[1] : program[1] + program[4]]))
    return header[4], segments


def link(directory, history_bytes, capture_bytes):
    prefix = arm_prefix()
    assembly = STARTUP
    if history_bytes:
        assembly += f'.section .sleep_history,"aw",%nobits\n.space {history_bytes}\n'
    if capture_bytes:
        assembly += f'.section .capture_stage,"aw",%nobits\n.space {capture_bytes}\n'
    source, obj, elf = (
        directory / name for name in ("layout.S", "layout.o", "layout.elf")
    )
    source.write_text(assembly)
    subprocess.run(
        [prefix + "as", "-mcpu=cortex-r4", str(source), "-o", str(obj)], check=True
    )
    command = [prefix + "ld", "-T", LINKER_SCRIPT, str(obj), "-o", str(elf)]
    return subprocess.run(command, cwd=ROOT, text=True, capture_output=True), elf


def test_history_section_does_not_change_the_loaded_image(tmp_path):
    images = []
    for history_bytes in (0, 72240):
        result, elf = link(tmp_path, history_bytes, 0)
        assert result.returncode == 0, result.stderr
        images.append(load_segments(elf.read_bytes()))
    assert images[0] == images[1]


@pytest.mark.parametrize(
    "history_bytes, capture_bytes, message",
    [(72232, 0, "MSS/DSS contract"), (72240, 8, "combined memory layout")],
)
def test_wrong_history_size_or_capture_overlap_fails_to_link(
    history_bytes, capture_bytes, message, tmp_path
):
    result, _ = link(tmp_path, history_bytes, capture_bytes)
    assert result.returncode != 0
    assert message in result.stderr
