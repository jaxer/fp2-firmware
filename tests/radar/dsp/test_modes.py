"""Fall and sleep DSP kernels are bit-exact with their scalar reference implementations.

`dss_modes_reference.c` holds plain scalar versions of the kernels; `modes.c`
drives both with the same random inputs. The kernels are built twice: as plain
C, and with the TI compiler's integer intrinsics emulated on the host
(`dss_ti_integer_emulation.h`), which checks the intrinsic code path's
arithmetic but not C674x scheduling or timing.
"""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess

import pytest

from tests.support import CC, C_FLAGS, FW

HERE = Path(__file__).parent
TUNED = """dss_fall_cfar dss_fall_fft dss_fall_angle dss_fall_conv dss_fall_network dss_fall_tensor
 dss_fall_input dss_fall_window dss_fall_motion dss_fall_static dss_sleep_capon dss_sleep_spectrum
 dss_sleep_cloud""".split()
SHARED = """dss_fall_doppler dss_fall_twiddle dss_fall_presence dss_fall_points dss_fall_steering dss_angle
 dss_doppler dss_direction dss_steering dss_cfar dss_sleep_fine dss_sleep_points""".split()
TI_INTRINSICS = [
    "-D__TI_COMPILER_VERSION__=8030013",
    "-include",
    str(HERE / "dss_ti_integer_emulation.h"),
    "-Wno-unknown-pragmas",
]


def compile_objects(folder, jobs):
    base = [CC, *C_FLAGS, *FW.include_flags(), "-I" + str(HERE), "-I" + str(folder)]

    def compile_one(job):
        source, output, flags = job
        subprocess.run(
            [*base, *flags, "-c", str(source), "-o", str(output)], check=True
        )
        return str(output)

    with ThreadPoolExecutor(max_workers=4) as pool:
        return list(pool.map(compile_one, jobs))


@pytest.fixture(scope="module")
def shared_objects(tmp_path_factory):
    folder = tmp_path_factory.mktemp("dss-modes")
    (folder / "c6x.h").write_text('#include "dss_ti_integer_emulation.h"\n')
    jobs = [(FW[name + ".c"], folder / (name + ".o"), []) for name in SHARED]
    jobs += [
        (HERE / "dss_modes_reference.c", folder / "reference.o", []),
        (HERE / "modes.c", folder / "driver.o", []),
    ]
    return folder, compile_objects(folder, jobs)


@pytest.mark.parametrize("variant", ["plain-c", "ti-integer-intrinsics"])
def test_kernels_match_scalar_reference(variant, shared_objects):
    folder, shared = shared_objects
    flags = TI_INTRINSICS if variant == "ti-integer-intrinsics" else []
    tuned = compile_objects(
        folder,
        [(FW[name + ".c"], folder / f"{variant}-{name}.o", flags) for name in TUNED],
    )
    program = folder / variant
    subprocess.run([CC, *shared, *tuned, "-lm", "-o", str(program)], check=True)
    subprocess.run([str(program)], check=True)
