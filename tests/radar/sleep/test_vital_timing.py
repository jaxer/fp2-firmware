"""Sleep vital kernels with bench timing enabled equal their reference implementations.

`signal_reference.inc` and `vitals_reference.inc` are plain implementations of
the signal and vitals stages; `timing.c` checks records and persistent state.
"""

from pathlib import Path
import subprocess

from tests.support import CC, C_FLAGS, FW, firmware, run_c

HERE = Path(__file__).parent
RENAMES = [
    "-Dfp2_dss_sleep_signal_init=reference_signal_init",
    "-Dfp2_dss_sleep_signal=reference_signal",
    "-Dfp2_dss_sleep_vitals_init=reference_vitals_init",
    "-Dfp2_dss_sleep_measure_vitals=reference_measure_vitals",
]
KERNELS = firmware(
    "dss_sleep_signal",
    "dss_sleep_vitals",
    "dss_sleep_spectrum",
    "dss_sleep_waveform",
    "dss_sleep_phase",
    "dss_sleep_filter",
    "dss_sleep_rate",
    "dss_sleep_peaks",
    "dss_sleep_vital_log",
    "dss_doppler",
)


def test_timed_kernels_match_reference(tmp_path):
    references = []
    for part in ("signal", "vitals"):
        output = tmp_path / (part + ".o")
        command = [
            CC,
            *C_FLAGS,
            *FW.include_flags(),
            *RENAMES,
            "-x",
            "c",
            "-c",
            str(HERE / f"{part}_reference.inc"),
        ]
        subprocess.run([*command, "-o", str(output)], check=True)
        references.append(output)
    run_c(
        tmp_path,
        "timing",
        "-DFP2_RADAR_BENCH",
        HERE / "timing.c",
        *references,
        *KERNELS,
    )
