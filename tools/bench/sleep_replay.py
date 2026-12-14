"""Offline replay of real, timing-only sleep range slices; no device access.

A slice contains all48×12 IQ values for one range, its calibration, all187
spectrum cells and their on-device range-noise estimates. This proves that
range's conditioning/spectrum and CFAR column, not an entire frame or tracker.
"""

import argparse
import ctypes
import json
import math
import os
from pathlib import Path
import struct
import subprocess
import tempfile

from tools.build.source_paths import FirmwareSources

WRAPPER = r"""
#include "dss_sleep_capon.h"
#include "dss_cfar.c"
void replay_row(const int16_t *raw,const float *cal,unsigned positive,unsigned negative,float *power) {
 Fp2RadarPhaseCalibration calibration={0};
 for(unsigned a=0;a<12;++a) calibration.pairs[a]=(Fp2DssComplexImRe){cal[2*a],cal[2*a+1]};
 Fp2DssComplexImRe azimuth[187*12],elevation[FP2_DSS_SLEEP_ELEVATION_BINS*12];
 fp2_dss_sleep_capon_steering(&calibration,azimuth,elevation);
 Fp2DssSleepCaponRange work={0};
 Fp2DssIq16 row[576];memcpy(row,raw,sizeof(row));float peak;
 fp2_dss_sleep_capon_range(&work,row,(uint8_t)positive,(uint8_t)negative,azimuth,1,power,&peak);
}
void replay_column(const float *power,const float *noise,unsigned *counts,unsigned end,int range,float *accepted) {
 static float heat[187*128],peaks[128];
 const Fp2DssCfarConfig config={.range_count=128,.angle_count=187,.range_window=8,.range_guard=4,
   .angle_window=12,.angle_guard=12,.range_skip_low=3,.range_skip_high=4,
   .angle_skip_low=2,.angle_skip_high=2,.angle_pass=true,.peak_filter=true,
   .angle_threshold=8,.sidelobe_fraction=0.4f};
 float peak=0;for(unsigned a=0;a<187;++a) {heat[a*128+range]=power[a];if(power[a]>peak) peak=power[a];}
 peaks[range]=peak;counts[0]=counts[1]=counts[2]=0;
 const float scale=refined_reciprocal(12)*8.0f;
 for(unsigned a=2;a<end;++a) if(power[a]>noise[a]*5.0f) {
   ++counts[0];
   if(power[a]>angle_threshold(&config,heat,a,range,scale,true)) ++counts[1];
   else if(peak_accepts(&config,heat,peaks,a,range,power[a],true)) ++counts[2];
   else continue;
   if(accepted) accepted[a]=power[a]*refined_reciprocal(noise[a]);
 }
}
"""


def build(directory, timeout=120):
    sources = FirmwareSources()
    directory = Path(directory)
    code = directory / "replay.c"
    code.write_text("#include <string.h>\n" + WRAPPER)
    library = directory / "replay.so"
    names = (
        "dss_sleep_capon.c",
        "dss_angle.c",
        "dss_direction.c",
        "dss_steering.c",
        "dss_doppler.c",
    )
    subprocess.run(
        [
            os.environ.get("CC", "cc"),
            "-std=c11",
            "-O2",
            "-ffp-contract=off",
            "-DFP2_DSS_TABLE_SEEDS",
            "-DFP2_DSS_REPLAY_TI_SLEEP",
            "-shared",
            "-fPIC",
            "-Wall",
            "-Wextra",
            "-Werror",
            *sources.include_flags(),
            str(code),
            *(str(sources[n]) for n in names),
            "-lm",
            "-o",
            str(library),
        ],
        check=True,
        timeout=timeout,
    )
    result = ctypes.CDLL(str(library))
    floats = ctypes.POINTER(ctypes.c_float)
    result.replay_row.argtypes = [
        ctypes.c_void_p,
        floats,
        ctypes.c_uint,
        ctypes.c_uint,
        floats,
    ]
    result.replay_column.argtypes = [
        floats,
        floats,
        ctypes.POINTER(ctypes.c_uint),
        ctypes.c_uint,
        ctypes.c_int,
        floats,
    ]
    return result


def replay(library, record):
    from .reports import ENUMS

    words = record["words"]
    at = lambda name: ENUMS["FP2_SLEEP_DETAIL_" + name]

    def floats(start, count):
        return (ctypes.c_float * count).from_buffer_copy(
            struct.pack("<" + "I" * count, *words[start : start + count])
        )

    raw = ctypes.create_string_buffer(bytes.fromhex(record["raw_iq_hex"]))
    if len(raw.raw) != 2305:
        raise ValueError("sleep slice must contain exactly2304 IQ bytes")
    actual = (ctypes.c_float * 187)()
    cal = floats(at("CALIBRATION"), 24)
    library.replay_row(
        raw, cal, record["positive_phase"], record["negative_phase"], actual
    )
    expected = floats(at("POWER"), 187)
    noise = floats(at("NOISE"), 187)
    errors = [
        abs(a - b) / max(abs(b), 1e-30)
        for a, b in zip(actual, expected)
        if math.isfinite(a) and math.isfinite(b)
    ]
    bad_host = sum(not math.isfinite(x) for x in actual)
    bad_device = sum(not math.isfinite(x) for x in expected)
    mismatches = sum(
        struct.pack("<f", a) != struct.pack("<f", b) for a, b in zip(actual, expected)
    )
    end = 2 + min(183, record["cfar"]["angles_done"])
    if not 3 <= record["range_bin"] < 124:
        raise ValueError("sleep slice outside the CFAR range grid")
    counts = (ctypes.c_uint * 3)()
    library.replay_column(expected, noise, counts, end, record["range_bin"], None)
    finite_angles = [a for a in range(187) if math.isfinite(expected[a])]
    peak = max(finite_angles, key=lambda a: expected[a]) if finite_angles else None

    def finite(x):
        return x if math.isfinite(x) else None

    return dict(
        frame=record["frame"],
        frame_class=record["frame_class"],
        range_bin=record["range_bin"],
        spectrum_bit_mismatches=mismatches,
        host_nonfinite=bad_host,
        device_nonfinite=bad_device,
        replay_passed=not (bad_host or bad_device or mismatches),
        spectrum_max_relative_error=finite(max(errors)) if errors else None,
        spectrum_rms_relative_error=finite(
            math.sqrt(sum(x * x for x in errors) / len(errors))
        )
        if errors
        else None,
        peak_angle_index=peak,
        peak_power=finite(expected[peak]) if peak is not None else None,
        noise_nonfinite=sum(not math.isfinite(noise[a]) for a in range(2, end)),
        range_gate_passes=counts[0],
        angular_accepts=counts[1],
        peak_accepts=counts[2],
        accepted_column_cells=counts[1] + counts[2],
        note="Actual recorded range-noise estimates; other range columns are not replayed. A truncated CFAR scan is identified by cfar.angles_done.",
    )


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument(
        "--session-result",
        type=Path,
        help="limit to the verified post-readback boot from sleep-session JSON",
    )
    args = parser.parse_args(argv)
    since = 0
    if args.session_result:
        session = json.loads(args.session_result.read_text())["result"]
        if (
            not session.get("installed_verified")
            or session.get("running_generation") != session["generation"]
        ):
            parser.error("session does not establish a verified boot")
        since = session["readiness_started"]
    with args.log.open() as stream:
        rows = [
            e["detail"]
            for e in map(json.loads, stream)
            if e.get("kind") == "sleep_detail" and e["t"] >= since
        ]
    if not rows:
        parser.error(
            "no complete sleep_detail records: keep the timing release running and collect for at least30seconds"
        )
    with tempfile.TemporaryDirectory(prefix="fp2-sleep-replay-") as work:
        library = build(work)
        results = [replay(library, row) for row in rows]
    print(
        json.dumps(
            dict(records=results, scope="recorded range slices only"),
            indent=2,
            allow_nan=False,
        )
    )
    return 0 if all(row["replay_passed"] for row in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
