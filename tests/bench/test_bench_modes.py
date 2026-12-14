"""Mode telemetry and build policy at offline ports; never contacts a device."""

import json
from pathlib import Path
import shlex
import subprocess
import tempfile
import types
import unittest
from tools.bench.artifacts import Artifacts
from tools.bench.profile import BenchError, ROOT
from tools.bench.reports import (
    Decoder,
    SCHEMAS,
    MAGICS,
    BUDGETS,
    timing_report,
    mode_observations,
)


def snapshot(decoder, app, frame=10, **override):
    values = dict(
        sequence=frame * 2,
        magic=MAGICS[app],
        frame=frame,
        total=1000000,
        longest=2000000,
        longest_frame=frame,
        budget=BUDGETS[app],
        cache=3 if app == "fall" else 1,
    )
    values.update(override)
    for i, name in enumerate(SCHEMAS[app]):
        decoder.ingest(
            dict(
                kind="log",
                t=frame / 10,
                message=f"bench {0x60 + i:02x}={values.get(name, 0):08x}",
            )
        )


class ModeReportTests(unittest.TestCase):
    def test_sleep_block_cfar_is_bit_identical_to_scalar_for_two_thousand_maps(self):
        import ctypes
        import os
        import subprocess
        import numpy as np
        from tools.build.source_paths import FirmwareSources

        class Hit(ctypes.Structure):
            _fields_ = [
                ("range", ctypes.c_uint16),
                ("angle", ctypes.c_uint16),
                ("noise", ctypes.c_float),
                ("snr", ctypes.c_float),
            ]

        paths = FirmwareSources()
        with tempfile.TemporaryDirectory() as work:
            functions = []
            for name, flags in (
                ("scalar", ["-DFP2_DSS_SLEEP_CFAR_SCALAR"]),
                ("block", []),
            ):
                lib = Path(work) / (name + ".so")
                subprocess.run(
                    [
                        os.environ.get("CC", "cc"),
                        "-std=c11",
                        "-O2",
                        "-ffp-contract=off",
                        "-shared",
                        "-fPIC",
                        "-Wall",
                        "-Wextra",
                        "-Werror",
                        *flags,
                        *paths.include_flags(),
                        str(paths["dss_cfar.c"]),
                        "-lm",
                        "-o",
                        str(lib),
                    ],
                    check=True,
                )
                fn = ctypes.CDLL(str(lib)).fp2_dss_sleep_cfar
                fn.argtypes = [
                    ctypes.c_void_p,
                    ctypes.c_void_p,
                    ctypes.POINTER(Hit),
                    ctypes.c_size_t,
                ]
                fn.restype = ctypes.c_size_t
                functions.append(fn)
            rng = np.random.default_rng(39)
            for case in range(2000):
                heat = rng.uniform(0.01, 2, (187, 128)).astype(np.float32)
                if case % 4 == 0:
                    heat = np.ldexp(heat, rng.integers(-100, 100, heat.shape)).astype(
                        np.float32
                    )
                if case % 4 == 1:
                    heat[:, ::4] = 0
                if case % 4 == 2:
                    heat.flat[rng.integers(heat.size, size=300)] *= 1000
                if case % 17 == 0:
                    heat[0, :] = np.nan
                    heat[-1, ::3] = np.inf
                if case % 23 == 0:
                    heat[:, ::7] = np.nextafter(np.float32(0), np.float32(1))
                    heat[:, 2::19] = np.finfo(np.float32).max
                    heat[:, 3::19] = -np.float32(0)
                if case % 19 == 0:
                    heat = -heat
                peaks = np.max(heat, axis=0).astype(np.float32)
                capacity = (0, 1, 7, 150, 151)[case % 5]
                results = []
                for fn in functions:
                    hits = (Hit * 151)()
                    n = fn(heat.ctypes.data, peaks.ctypes.data, hits, capacity)
                    results.append((n, ctypes.string_at(hits, n * ctypes.sizeof(Hit))))
                self.assertEqual(results[0], results[1], f"case{case}")

    def test_sleep_detail_record_preserves_recorded_iq_and_replays_through_the_host_kernel(
        self,
    ):
        import ctypes
        import struct
        import numpy as np
        from tools.bench import sleep_replay
        from tools.bench.reports import ENUMS

        with tempfile.TemporaryDirectory() as work:
            lib = sleep_replay.build(work)
            words = [0] * ENUMS["FP2_SLEEP_DETAIL_WORDS"]
            at = lambda name: ENUMS["FP2_SLEEP_DETAIL_" + name]
            bits = lambda f: struct.unpack("<I", struct.pack("<f", f))[0]
            words[:8] = [
                70,
                ENUMS["FP2_MODE_CLOUD"],
                19,
                2,
                0,
                bits(0.063),
                2,
                0x53445031,
            ]
            cal = (ctypes.c_float * 24)(*([0, 1] * 12))
            words[at("CALIBRATION") : at("CALIBRATION") + 24] = list(
                struct.unpack("<24I", bytes(cal))
            )
            raw = (
                np.random.default_rng(44)
                .integers(-1000, 1000, 1152, dtype=np.int16)
                .tobytes()
            )
            words[at("IQ") : at("IQ") + 576] = struct.unpack("<576I", raw)
            iq = ctypes.create_string_buffer(raw)
            power = (ctypes.c_float * 187)()
            lib.replay_row(iq, cal, 2, 0, power)
            # Independent result from the linked TI sleep timing DSS under
            # NativeReplay(table_seeds=True). This row exercises the order
            # of the diagonal addition as well as the reciprocal seeds.
            import hashlib

            self.assertEqual(
                hashlib.sha256(bytes(power)).hexdigest(),
                "eb8dd8a284d215766dfa53cd922cb34f66c449e2ef615615e0d22ef31f22565f",
            )
            words[at("POWER") : at("POWER") + 187] = struct.unpack(
                "<187I", bytes(power)
            )
            words[at("NOISE") : at("NOISE") + 187] = [bits(1)] * 187
            words[at("ANGLES_DONE")] = 183
            d = Decoder("sleep")
            d.sleep_detail_record(words, 0, 1.0, "test")
            self.assertEqual(len(d.sleep_details), 1)
            detail = d.sleep_details[-1]
            self.assertEqual(detail["raw_iq_hex"], raw.hex())
            self.assertEqual(detail["words"], words)
            self.assertEqual(
                sleep_replay.replay(lib, detail)["spectrum_bit_mismatches"], 0
            )
            self.assertTrue(sleep_replay.replay(lib, detail)["replay_passed"])
            # The direction replay needs the accepted angle indices
            # and ratio SNR, including the angular-peak fallback.
            column = ctypes.c_float * 187
            example = column(*([1.0] * 187))
            example[90] = 32.0
            counts = (ctypes.c_uint * 3)()
            accepted = column()
            lib.replay_column(
                example, column(*([2.0] * 187)), counts, 185, 19, accepted
            )
            self.assertEqual(list(counts), [1, 1, 0])
            self.assertEqual([i for i, x in enumerate(accepted) if x], [90])
            self.assertAlmostEqual(accepted[90], 16.0, places=4)
            # A single bit in a finite device word is still a failure.
            detail["words"][at("POWER")] ^= 1
            changed = sleep_replay.replay(lib, detail)
            self.assertFalse(changed["replay_passed"])
            self.assertEqual(changed["spectrum_bit_mismatches"], 1)
            # Canonical TI NaNs are not a successful replay, even when both
            # kernels encounter the same invalid covariance.
            detail["words"][at("POWER") : at("POWER") + 187] = [0x7FFFFFFF] * 187
            invalid = sleep_replay.replay(lib, detail)
            self.assertFalse(invalid["replay_passed"])
            self.assertEqual(invalid["device_nonfinite"], 187)

    def test_unacquired_heartbeat_contains_fresh_absence_without_valid_rates(self):
        import ctypes
        from tests.support import CC, C_FLAGS, FW

        Emit = ctypes.CFUNCTYPE(
            None, ctypes.c_void_p, ctypes.c_uint8, ctypes.c_void_p, ctypes.c_size_t
        )
        with tempfile.TemporaryDirectory() as name:
            library = Path(name) / "mss_sleep.so"
            subprocess.run(
                [
                    CC,
                    *C_FLAGS,
                    "-shared",
                    "-fPIC",
                    str(FW["mss_sleep.c"]),
                    *FW.include_flags(),
                    "-o",
                    str(library),
                ],
                check=True,
            )
            source = ctypes.CDLL(str(library))
            source.fp2_mss_sleep_report_unacquired.argtypes = [
                Emit,
                ctypes.c_void_p,
                ctypes.c_bool,
            ]
            messages = []

            @Emit
            def emit(_context, operation, data, size):
                messages.append((operation, ctypes.string_at(data, size)))

            source.fp2_mss_sleep_report_unacquired(emit, None, True)
            payloads = {
                int.from_bytes(p[:2], "big"): p for op, p in messages if op == 5
            }
            self.assertEqual(set(payloads), {0x167, 0x171, 0x161, 0x117, 0x159})
            self.assertEqual(payloads[0x167][-1], 0)
            self.assertEqual(payloads[0x171][-1], 1)
            self.assertEqual(payloads[0x161][-1], 0)
            self.assertEqual(payloads[0x159][5:], bytes(12))

    def test_sleep_cfar_deadline_returns_an_exact_hit_prefix_and_handles_clock_wrap(
        self,
    ):
        import os
        import subprocess
        from tools.build.source_paths import FirmwareSources

        code = r"""
#include "dss_cfar.h"
#include <assert.h>
#include <string.h>
static uint32_t clock_word;
uint32_t fp2_dss_sleep_test_cycles(void) { return clock_word++; }
static float heat[187*128],peak[128];
int main(void) {
 for (unsigned i=0;i<187*128;++i) heat[i]=1;
 for (unsigned i=0;i<128;++i) peak[i]=1000;
 heat[5*128+20]=heat[15*128+40]=heat[35*128+60]=1000;
 Fp2DssCfarHit full[150],bounded[150]; bool stopped;
 const size_t n=fp2_dss_sleep_cfar(heat,peak,full,150);
 assert(n==3);
 for (unsigned wrap=0;wrap<2;++wrap) {
  const uint32_t started=wrap ? UINT32_C(0xfffffff0) : 0;
  clock_word=started;
  const size_t count=fp2_dss_sleep_cfar_bounded(heat,peak,bounded,150,started,20,&stopped);
  assert(stopped && count==2 && !memcmp(full,bounded,count*sizeof(*full)));
 }
 clock_word=0;
 assert(fp2_dss_sleep_cfar_bounded(heat,peak,bounded,150,0,0,&stopped)==n);
 assert(!stopped && !memcmp(full,bounded,n*sizeof(*full)));
 return 0;
}
"""
        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)
            src = folder / "deadline.c"
            src.write_text(code)
            fw = FirmwareSources()
            binary = folder / "deadline"
            subprocess.run(
                [
                    os.environ.get("CC", "cc"),
                    "-std=c11",
                    "-O2",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-ffp-contract=off",
                    "-DFP2_DSS_SLEEP_TEST_CLOCK",
                    *fw.include_flags(),
                    str(src),
                    str(fw["dss_cfar.c"]),
                    "-lm",
                    "-o",
                    str(binary),
                ],
                check=True,
            )
            subprocess.run([binary], check=True)

    def test_sleep_refinement_uses_full_hit_list_until_deadline_and_observes_failed_attempts(
        self,
    ):
        import os
        import subprocess
        from tools.build.source_paths import FirmwareSources

        code = r"""
#include "dss_sleep_cloud.h"
#include "radar_bench.h"
#include <assert.h>
#include <math.h>
#include <string.h>
uint32_t fp2_dss_bench[FP2_BENCH_WORDS+FP2_SLEEP_OBS_WORDS];
uint32_t fp2_dss_bench_cycles(void) { return 0; }
static unsigned inverse_calls,direction_calls;
static uint32_t clock_word;
static bool charge;
uint32_t fp2_dss_sleep_test_cycles(void) { return clock_word; }
static bool inverse_ok=true;
static Fp2DssSleepCloud state;
static Fp2DssSleepCube cube[2];
static Fp2RadarSleepHeatmapBuffer heat;
static Fp2RadarSleepPoints points;
bool fp2_dss_sleep_capon_range(Fp2DssSleepCaponRange *w,Fp2DssIq16 *r,uint8_t pos,uint8_t neg,const Fp2DssComplexImRe *a,size_t stride,float *p,float *peak) {
 (void)w;(void)r;(void)pos;(void)neg;(void)a;(void)p;(void)stride;*peak=10; return true;
}
size_t fp2_dss_sleep_cfar_bounded(const float *h,const float *p,Fp2DssCfarHit *hits,size_t n,uint32_t start,uint32_t budget,bool *stop) {
 (void)h;(void)p;(void)start;(void)budget;*stop=false;
 for (size_t i=0;i<n;++i) hits[i]=(Fp2DssCfarHit){.range=19,.angle=20};
 return n;
}
size_t fp2_dss_sleep_cfar(const float *h,const float *p,Fp2DssCfarHit *hits,size_t n) {
 bool stop;return fp2_dss_sleep_cfar_bounded(h,p,hits,n,0,0,&stop);
}
bool fp2_dss_sleep_fine_inverse(Fp2DssSleepFineWorkspace *w,const Fp2DssIq16 *s,Fp2DssComplexImRe *p) {
 (void)w;(void)s;(void)p;++inverse_calls;return inverse_ok;
}
bool fp2_dss_sleep_fine_direction(Fp2DssSleepFineWorkspace *w,const Fp2DssIq16 *s,const Fp2DssComplexImRe *p,uint16_t a,const Fp2DssComplexImRe *az,const Fp2DssComplexImRe *el,const Fp2DssComplex *t,float *power,Fp2DssDirection *dir,uint16_t *bin) {
 (void)w;(void)s;(void)p;(void)a;(void)az;(void)el;(void)t;(void)power;(void)dir;(void)bin;
 ++direction_calls;
 if (charge && direction_calls==81) clock_word+=FP2_DSS_SLEEP_REFINE_STOP_CYCLES;
 return false;
}
void fp2_dss_sleep_start_points(Fp2RadarSleepPoints *p) { memset(p,0,sizeof(*p)); }
size_t fp2_dss_sleep_append_points(Fp2RadarSleepPoints *p,const Fp2DssSleepPointGrid *g,const Fp2DssCfarHit *h,const Fp2DssSleepPointDirection *d,size_t n,size_t b) {
 (void)p;(void)g;(void)h;(void)d;(void)n;(void)b;return 0;
}
int main(void) {
 Fp2DssSleepCloudProfile profile={.range_step=.063197516f};Fp2RadarSleepBenchmarks timing={0};
 for (unsigned r=3;r<124;++r) for (unsigned c=0;c<48;++c) cube[0][r][c*12+4].real=r==19?1000:10;
 fp2_dss_sleep_cloud(&state,&profile,cube,&heat,&points,&timing);
 const unsigned limit=FP2_DSS_SLEEP_CFAR_MAX_HITS;
 assert(limit==150);
 assert(inverse_calls==1 && direction_calls==limit);
 inverse_ok=false;inverse_calls=direction_calls=0;
 fp2_dss_sleep_cloud(&state,&profile,cube,&heat,&points,&timing);
 assert(inverse_calls==limit && !direction_calls && !points.dynamic_count);
#ifdef FP2_RADAR_BENCH
 uint32_t *o=fp2_dss_bench+FP2_BENCH_WORDS;
 assert(o[FP2_SLEEP_OBS_SEQUENCE]==4 && o[FP2_SLEEP_OBS_RAW_PEAK_BIN]==19);
 assert(o[FP2_SLEEP_OBS_RAW_NONZERO]==5808 && !o[FP2_SLEEP_OBS_RAW_SATURATED]);
 union {uint32_t u;float f;} power={.u=o[FP2_SLEEP_OBS_RAW_REF_POWER]};
#ifdef FP2_SLEEP_EMPTY_ROOM_CHECK
 assert(power.f==100 && (o[FP2_SLEEP_OBS_RAW_PHASE_VALID]>>16)==11);
#else
 assert(power.f==1000000);
#endif
 assert(o[FP2_SLEEP_OBS_CLOUD_HITS]==300 && !o[FP2_SLEEP_OBS_CLOUD_POINTS]);
 assert(o[FP2_SLEEP_OBS_INVERSE_FAILS]==limit && o[FP2_SLEEP_OBS_DIRECTION_REJECTS]==limit);
 assert(!o[FP2_SLEEP_OBS_EXHAUSTED_FRAMES]);
 inverse_ok=charge=true;
 for (unsigned wrap=0;wrap<2;++wrap) {
  clock_word=wrap ? UINT32_C(0xfffffff0) : 0;
  direction_calls=0;
  fp2_dss_sleep_cloud(&state,&profile,cube,&heat,&points,&timing);
  assert(direction_calls==81);
 }
 assert(o[FP2_SLEEP_OBS_EXHAUSTED_FRAMES]==2);
 for (unsigned i=4;i<14;++i) fp2_dss_sleep_cloud(&state,&profile,cube,&heat,&points,&timing);
 assert((o[FP2_SLEEP_OBS_RAW_PHASE_VALID]&65535)==14);
#endif
 return 0;
}
"""
        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)
            src = folder / "caps.c"
            src.write_text(code)
            fw = FirmwareSources()
            bench = [
                "-DFP2_RADAR_BENCH",
                "-DFP2_RADAR_BENCH_TEST_CLOCK",
                "-DFP2_DSS_SLEEP_TEST_CLOCK",
            ]
            for flags in (
                [],
                ["-DFP2_DSS_SLEEP_UNBOUNDED=1"],
                bench,
                [*bench, "-DFP2_SLEEP_EMPTY_ROOM_CHECK"],
            ):
                binary = folder / "caps"
                subprocess.run(
                    [
                        os.environ.get("CC", "cc"),
                        "-std=c11",
                        "-O2",
                        "-Wall",
                        "-Wextra",
                        "-Werror",
                        "-Wno-array-parameter",
                        "-ffp-contract=off",
                        "-ffunction-sections",
                        "-fdata-sections",
                        *flags,
                        *fw.include_flags(),
                        str(src),
                        str(fw["dss_sleep_cloud.c"]),
                        "-Wl,-dead_strip"
                        if __import__("sys").platform == "darwin"
                        else "-Wl,--gc-sections",
                        "-lm",
                        "-o",
                        str(binary),
                    ],
                    check=True,
                )
                subprocess.run([binary], check=True)

    def test_named_sleep_observation_is_logged_only_after_a_complete_snapshot(self):
        import io
        import struct
        from tools.bench.cli import record_event
        from tools.bench.reports import SLEEP_SENSOR_FIELDS

        stream = io.StringIO()
        decoder = Decoder("sleep")
        values = dict(
            magic=0x534C5035,
            obs_valid=1,
            obs_raw_peak_bin=19,
            obs_raw_peak_power=struct.unpack("<I", struct.pack("<f", 1000000))[0],
        )
        for slot, name in SLEEP_SENSOR_FIELDS.items():
            record_event(
                stream,
                decoder,
                dict(
                    kind="log",
                    t=slot,
                    message=f"bench {slot:02x}={values.get(name, 0):08x}",
                ),
                0,
            )
        rows = [json.loads(line) for line in stream.getvalue().splitlines()]
        named = [row for row in rows if row["kind"] == "sleep_observation"]
        self.assertEqual(len(named), 1)
        self.assertEqual(named[0]["sensor"]["obs_raw_peak_bin"], 19)
        self.assertEqual(named[0]["sensor"]["obs_raw_ref_bin"], 19)
        self.assertEqual(named[0]["sensor"]["obs_raw_peak_power"], 1000000)
        self.assertIsNone(named[0]["sensor"]["obs_raw_dispersion"])
        self.assertEqual(len(rows), len(SLEEP_SENSOR_FIELDS) + 1)

    def test_sleep_observation_requires_both_published_seqlocks(self):
        import os
        import re
        import subprocess
        from tools.build.source_paths import FirmwareSources

        header = (ROOT / "radar/platform/iwr6843/mss/mss_bench.h").read_text()
        helper = re.search(
            r"static inline bool fp2_mss_sleep_observation_snapshot.*?\n}", header, re.S
        )[0]
        code = (
            """
#include <stdbool.h>
#include "radar_bench.h"
#include <assert.h>
static uint32_t source[FP2_BENCH_WORDS+FP2_SLEEP_OBS_WORDS];
#define FP2_RADAR_BENCH_DSS ((uintptr_t)source-UINT32_C(0x57000000))
"""
            + helper
            + """
int main(void) {
 uint32_t out[FP2_SLEEP_OBS_WORDS];uint32_t *tail=source+FP2_BENCH_WORDS;
 tail[FP2_SLEEP_OBS_MAGIC]=FP2_SLEEP_OBS_MAGIC_VALUE;
 tail[FP2_SLEEP_OBS_SEQUENCE]=2;
 assert(fp2_mss_sleep_observation_snapshot(out));
 source[FP2_BENCH_SEQUENCE]=1;
 assert(!fp2_mss_sleep_observation_snapshot(out));
 source[FP2_BENCH_SEQUENCE]=2;tail[FP2_SLEEP_OBS_SEQUENCE]=3;
 assert(!fp2_mss_sleep_observation_snapshot(out));
 tail[FP2_SLEEP_OBS_SEQUENCE]=4;tail[FP2_SLEEP_OBS_MAGIC]=0;
 assert(!fp2_mss_sleep_observation_snapshot(out));return 0;
}
"""
        )
        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)
            src = folder / "snapshot.c"
            src.write_text(code)
            binary = folder / "snapshot"
            subprocess.run(
                [
                    os.environ.get("CC", "cc"),
                    "-std=c11",
                    "-O2",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    *FirmwareSources().include_flags(),
                    str(src),
                    "-o",
                    str(binary),
                ],
                check=True,
            )
            subprocess.run([binary], check=True)

    def test_explicit_reboot_starts_a_new_lifetime_for_the_sleep_gate(self):
        from tools.bench.reports import SLEEP_SENSOR_FIELDS

        d = Decoder("sleep")
        snapshot(d, "sleep", 48662, overruns=1)
        d.sleep_exhausted_frames = 93
        d.begin_boot()
        self.assertIsNone(d.latest_snapshot)
        values = dict(
            magic=0x534C5035, obs_valid=1, obs_raw_phase_valid=(11 << 16) | 14
        )
        for slot, name in SLEEP_SENSOR_FIELDS.items():
            d.ingest(
                dict(
                    kind="log",
                    t=slot,
                    message=f"bench {slot:02x}={values.get(name, 0):08x}",
                )
            )
        self.assertEqual(d.sleep_sensor["obs_raw_ref_bin"], 11)
        self.assertEqual(d.sleep_sensor["obs_raw_phase_valid"], 14)
        for frame in (10, 20, 30):
            snapshot(d, "sleep", frame)
        report = timing_report(d, app="sleep")
        self.assertTrue(report["caps_passed"])
        self.assertEqual(report["lifetime"]["exhausted_frames"], 0)
        self.assertEqual(len(d.samples), 3)

    def test_a_later_unavailable_probe_cannot_hide_reported_exhaustion(self):
        from tools.bench.reports import SLEEP_SENSOR_FIELDS

        d = Decoder("sleep")
        for valid, exhausted in ((1, 2), (0, 0)):
            values = dict(
                magic=0x534C5035, obs_valid=valid, obs_exhausted_frames=exhausted
            )
            for slot, name in SLEEP_SENSOR_FIELDS.items():
                d.ingest(
                    dict(
                        kind="log",
                        t=slot,
                        message=f"bench {slot:02x}={values.get(name, 0):08x}",
                    )
                )
        self.assertEqual(d.sleep_exhausted_frames, 2)
        for frame in (10, 20, 30):
            snapshot(d, "sleep", frame)
        report = timing_report(d, app="sleep")
        self.assertFalse(report["caps_passed"])
        self.assertEqual(report["lifetime"]["exhausted_frames"], 2)
        self.assertTrue(report["budget_passed"] and report["margin_passed"])

    def test_sleep_configured_adc_dma_hwa_cube_reaches_the_real_raw_probe(self):
        """Peripheral transport model, not a model of TI HWA rounding or RF SNR."""
        import ctypes
        import os
        import subprocess
        import numpy as np
        from tools.build.source_paths import FirmwareSources

        fw = FirmwareSources()
        wrapper = r"""
#include <string.h>
#include "radar_bench.h"
volatile uint32_t fp2_dss_bench[FP2_SLEEP_DETAIL_BASE+2*FP2_SLEEP_DETAIL_WORDS];
uint32_t fp2_dss_bench_cycles(void) { return 0; }
#include "dss_sleep_cloud.c"
void test_raw_probe(const Fp2DssIq16 *raw,uint32_t *out) {
 observe_raw(raw,1);
 for(unsigned i=0;i<FP2_SLEEP_OBS_WORDS;++i) out[i]=fp2_dss_bench[FP2_BENCH_WORDS+i];
}
void test_observation(uint32_t *out) {
 for(unsigned i=0;i<FP2_SLEEP_OBS_WORDS;++i) out[i]=fp2_dss_bench[FP2_BENCH_WORDS+i];
}
void test_capon_row(const Fp2DssIq16 *raw,float *power) {
 Fp2RadarPhaseCalibration cal={0};for(unsigned a=0;a<12;++a) cal.pairs[a].real=1;
 Fp2DssComplexImRe az[187*12],el[FP2_DSS_SLEEP_ELEVATION_BINS*12];
 fp2_dss_sleep_capon_steering(&cal,az,el);
 Fp2DssSleepCaponRange work={0};Fp2DssIq16 row[576];float peak;
 memcpy(row,raw,sizeof(row));fp2_dss_sleep_capon_range(&work,row,2,0,az,1,power,&peak);
}
void test_detail_cloud(const Fp2DssIq16 *raw,uint32_t *out) {
 static Fp2DssSleepCube cubes[2];static Fp2DssSleepCloud state;
 static Fp2RadarSleepHeatmapBuffer heat;static Fp2RadarSleepPoints points;Fp2RadarSleepBenchmarks timing;
 Fp2RadarPhaseCalibration cal={0};for(unsigned a=0;a<12;++a) cal.pairs[a].real=1;
 fp2_dss_sleep_cloud_init(&state,&cal);memcpy(cubes[0],raw,sizeof(cubes[0]));
 const Fp2DssSleepCloudProfile profile={.range_step=.063f,.velocity_step=.15f,.stationary_bins=2,.positive_phase=2,.negative_phase=0};
 state.frames=127;fp2_dss_bench[FP2_BENCH_FRAME_STARTS]=70;
 fp2_dss_sleep_cloud(&state,&profile,cubes,&heat,&points,&timing);
 for(unsigned i=0;i<FP2_SLEEP_DETAIL_WORDS;++i) out[i]=fp2_dss_bench[FP2_SLEEP_DETAIL_BASE+i];
}
"""
        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)
            src = folder / "path.c"
            src.write_text(wrapper)
            libpath = folder / "path.so"
            names = (
                "dss_angle.c",
                "dss_direction.c",
                "dss_doppler.c",
                "dss_steering.c",
                "dss_cfar.c",
                "dss_sleep_capon.c",
                "dss_sleep_fine.c",
                "dss_sleep_points.c",
                "mss_sleep_acquisition.c",
                "mss_sleep_dma.c",
            )
            subprocess.run(
                [
                    os.environ.get("CC", "cc"),
                    "-std=c11",
                    "-O2",
                    "-shared",
                    "-fPIC",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-ffp-contract=off",
                    "-DFP2_RADAR_BENCH",
                    "-DFP2_RADAR_BENCH_TEST_CLOCK",
                    "-DFP2_RADAR_SLEEP_APP",
                    *fw.include_flags(),
                    str(src),
                    *(str(fw[n]) for n in names),
                    "-lm",
                    "-o",
                    str(libpath),
                ],
                check=True,
            )
            lib = ctypes.CDLL(str(libpath))
            word = ctypes.c_uint32
            ptr = ctypes.POINTER(word)
            adc = (word * (0x34C // 4))()
            hwa = (word * 12)()
            params = (word * 128)()
            window = (word * 48)()
            cc = (word * (0x6000 // 4))()
            for fn, args in (
                ("open_adcbuf", [ptr]),
                ("configure_adcbuf", [ptr]),
                ("open_range_hwa", [ptr, ptr, ptr]),
                ("configure_range_hwa", [ptr, ptr, ptr]),
                ("configure_range_edma", [ptr, word, word]),
                ("prepare_output_edma", [ptr]),
            ):
                getattr(lib, "fp2_mss_sleep_" + fn).argtypes = args
            adc[0x260 // 4] = 1 << 17
            adc[0x33C // 4] = 1 << 13
            lib.fp2_mss_sleep_open_range_hwa(adc, hwa, params)
            lib.fp2_mss_sleep_configure_adcbuf(adc)
            lib.fp2_mss_sleep_configure_range_hwa(hwa, params, window)
            lib.fp2_mss_sleep_configure_range_edma(cc, 0x20000000, 0x40010000)

            def descriptor(channel):
                return [
                    int(x)
                    for x in cc[
                        0x4000 // 4 + channel * 8 : 0x4000 // 4 + channel * 8 + 8
                    ]
                ]

            def signed(x):
                return ctypes.c_int16(x).value

            cc[0x1020 // 4] = 0x60200  # Recorded EER: ADC9, HWA output17/18.

            def transport():
                # Interpret the actual configured AB-sync PaRAMs and HWA
                # addresses/strides. IQ exists only at the emulated DFE edge.
                memory = {
                    0x21000000: bytearray(0x8000),
                    0x21030000: bytearray(0x10000),
                    0x20000000: bytearray(0x90000),
                }

                def region(address):
                    for base, data in memory.items():
                        if base <= address < base + len(data):
                            return data, address - base
                    raise AssertionError(hex(address))

                def read(address, size):
                    data, off = region(address)
                    return data[off : off + size]

                def write(address, data):
                    target, off = region(address)
                    assert off + len(data) <= len(target)
                    target[off : off + len(data)] = data

                window96 = np.array(
                    list(window) + list(reversed(window)), dtype=float
                ) / (1 << 17)
                for chirp in range(144):
                    bank = chirp % 2
                    inp = descriptor(9)
                    out = descriptor(17 + bank)
                    fft = [
                        int(v) for v in params[(2 * bank + 1) * 8 : (2 * bank + 2) * 8]
                    ]
                    assert (
                        inp[7] == 2 and 1 <= out[7] <= 72 and inp[0] & 4 and out[0] & 4
                    )
                    for rx in range(4):
                        iq = np.zeros(96, dtype=complex)
                        if (
                            not adc[0x260 // 4] & (1 << 17)
                            and not adc[0x33C // 4] & (1 << 13)
                            and adc[0x33C // 4] & (1 << (6 + rx))
                        ):
                            iq = 14000 * np.exp(
                                1j
                                * (
                                    2 * np.pi * 19 * np.arange(96) / 128
                                    + chirp * 0.02
                                    + rx * 0.1
                                )
                            )
                        packed = (
                            np.stack((np.rint(iq.imag), np.rint(iq.real)), axis=1)
                            .astype("<i2")
                            .tobytes()
                        )
                        offset = (
                            adc[(0x340 // 4) + rx // 2] >> (16 * (rx % 2))
                        ) & 0x7FF
                        write(0x21000000 + offset * 16, packed)
                    a = inp[2] & 0xFFFF
                    b = inp[2] >> 16
                    for rx in range(b):
                        write(
                            inp[3]
                            + bank * signed(inp[6] >> 16)
                            + rx * signed(inp[4] >> 16),
                            read(inp[1] + rx * signed(inp[4]), a),
                        )
                    assert (fft[2] & 0xFFF) + 1 == 96 and (
                        (fft[2] >> 16) & 0xFFF
                    ) + 1 == 128
                    assert (fft[5] & 0xFFF) + 1 == 4 and (fft[6] >> 2) & 0xF == 7
                    for rx in range(4):
                        samples = []
                        for n in range(96):
                            raw = read(
                                0x21030000
                                + (fft[1] & 0xFFFF)
                                + n * (fft[3] & 0xFFFF)
                                + rx * (fft[4] & 0xFFFF),
                                4,
                            )
                            q, i = np.frombuffer(raw, dtype="<i2")
                            samples.append(complex(i, q))
                        # DFT/window preserves nonzero transport. Scaling here
                        # is explicit approximate HWA quantization, not a reference
                        # for accelerator rounding or an on-device FFT result.
                        spectrum = np.fft.fft(np.array(samples) * window96, 128) / (
                            1 << 10
                        )
                        for r, z in enumerate(spectrum):
                            raw = np.array(
                                [round(z.imag), round(z.real)], dtype="<i2"
                            ).tobytes()
                            write(
                                0x21030000
                                + (fft[1] >> 16)
                                + r * (fft[3] >> 16)
                                + rx * (fft[4] >> 16),
                                raw,
                            )
                    # HWA completion raises the configured request, not a
                    # CPU memcpy that bypasses event gating and PaRAM reload.
                    request = (fft[0] >> 9) & 15
                    channel = 17 + request
                    if not fft[0] & (1 << 8) or not cc[0x1020 // 4] & (1 << channel):
                        continue
                    assert channel == 17 + bank and out[0] & 4
                    for r in range(out[2] >> 16):
                        write(
                            out[3] + r * signed(out[4] >> 16),
                            read(out[1] + r * signed(out[4]), out[2] & 0xFFFF),
                        )
                    off = 0x4000 // 4 + channel * 8
                    cc[off + 1] += signed(out[6])
                    cc[off + 3] += signed(out[6] >> 16)
                    cc[off + 7] -= 1
                    if not cc[off + 7]:
                        if out[0] & (1 << 20):
                            cc[0x2068 // 4] |= 1 << ((out[0] >> 12) & 63)
                        link = out[5] & 0xFFFF
                        cc[off : off + 8] = cc[link // 4 : link // 4 + 8]
                return bytes(memory[0x20000000][:0x48000])

            from tools.bench.reports import ENUMS

            def probe(raw):
                iq = ctypes.create_string_buffer(raw)
                out = (word * ENUMS["FP2_SLEEP_OBS_WORDS"])()
                lib.test_raw_probe(iq, out)
                return out

            bad = transport()
            self.assertEqual(bad, bytes(len(bad)))
            self.assertEqual(probe(bad)[ENUMS["FP2_SLEEP_OBS_RAW_NONZERO"]], 0)
            # The deployed bin-0 tap and selected-lane raw count can disagree
            # without a mapping bug. The whole-cube mask makes this observable.
            head = bytearray(bad)
            import struct

            struct.pack_into("<hh", head, 2 * 4, 1, -1)
            head_probe = probe(bytes(head))
            self.assertEqual(head_probe[ENUMS["FP2_SLEEP_OBS_RAW_NONZERO"]], 0)
            self.assertEqual(head_probe[ENUMS["FP2_SLEEP_OBS_CUBE_NONZERO"]], 1)
            self.assertEqual(head_probe[ENUMS["FP2_SLEEP_OBS_CUBE_ANTENNAS"]], 4)
            self.assertEqual(head_probe[ENUMS["FP2_SLEEP_OBS_CUBE_RANGES0"]], 1)
            lib.fp2_mss_sleep_open_adcbuf(adc)
            lib.fp2_mss_sleep_configure_adcbuf(adc)
            good = transport()
            self.assertNotEqual(good, bytes(len(good)))
            observed = probe(good)
            self.assertGreater(observed[ENUMS["FP2_SLEEP_OBS_RAW_NONZERO"]], 0)
            self.assertEqual(observed[ENUMS["FP2_SLEEP_OBS_RAW_PEAK_BIN"]], 19)
            self.assertGreater(observed[ENUMS["FP2_SLEEP_OBS_RAW_REF_POWER"]], 0)
            self.assertTrue(cc[0x2068 // 4] & (1 << 16))
            details = (word * ENUMS["FP2_SLEEP_DETAIL_WORDS"])()
            lib.test_detail_cloud(ctypes.create_string_buffer(good), details)
            at = lambda name: ENUMS["FP2_SLEEP_DETAIL_" + name]
            self.assertEqual(details[at("FRAME")], 70)
            self.assertEqual(
                details[at("RAW_POWER") + 19],
                observed[ENUMS["FP2_SLEEP_OBS_RAW_REF_POWER"]],
            )
            self.assertEqual(
                struct.pack("<576I", *details[at("IQ") : at("IQ") + 576]),
                good[19 * 2304 : 20 * 2304],
            )
            lanes = np.frombuffer(good, dtype="<u4").reshape(128, 48, 12)
            self.assertEqual(
                list(details[at("LANES") : at("LANES") + 12]),
                np.count_nonzero(lanes, axis=(0, 1)).tolist(),
            )
            self.assertGreater(details[at("CELLS")], 0)
            # Session21's actual live AND shadow ADC PaRAMs use128-byte
            # destination steps for384-byte RX blocks. The last two HWA RX
            # regions are never touched; the real device retained stale data.
            for channel in (9, 64):
                cc[0x4000 // 4 + channel * 8 + 4] = 0x00800180
            overlapped = transport()
            physical = np.frombuffer(overlapped, dtype="<u4").reshape(128, 144, 4)
            self.assertFalse(np.any(physical[:, :, 2:]))
            self.assertTrue(lib.fp2_mss_sleep_prepare_output_edma(cc))
            for channel in (9, 64):
                self.assertEqual(descriptor(channel)[4], 0x01800180)
            restored = transport()
            physical = np.frombuffer(restored, dtype="<u4").reshape(128, 144, 4)
            self.assertTrue(np.all(np.any(physical[:, :, 2:], axis=(0, 1))))
            powers = (ctypes.c_float * 187)()
            lib.test_capon_row(
                ctypes.create_string_buffer(restored[19 * 2304 : 20 * 2304]), powers
            )
            self.assertTrue(np.all(np.isfinite(list(powers))))
            self.assertTrue(all(value > 0 for value in powers))
            self.assertEqual(
                word.in_dll(lib, "fp2_mss_sleep_stride_seen").value, 0x00800180
            )
            self.assertEqual(word.in_dll(lib, "fp2_mss_sleep_stride_repairs").value, 2)
            # Generation12 recorded an output PaRAM with zero DSTBIDX.
            # Replay that state through actual HWA requests and AB-sync/link
            # semantics, then run the source's new pre-arm postcondition.
            for channel in (17, 18, 66, 67):
                cc[0x4000 // 4 + channel * 8 + 4] = 16
            lost = probe(transport())
            self.assertEqual(lost[ENUMS["FP2_SLEEP_OBS_RAW_NONZERO"]], 0)
            self.assertEqual(lost[ENUMS["FP2_SLEEP_OBS_CUBE_RANGES1"]], 0)
            self.assertEqual(lost[ENUMS["FP2_SLEEP_OBS_CUBE_RANGES2"]], 0)
            self.assertEqual(lost[ENUMS["FP2_SLEEP_OBS_CUBE_RANGES3"]], 0)
            self.assertTrue(lib.fp2_mss_sleep_prepare_output_edma(cc))
            for channel in (17, 18, 66, 67):
                self.assertEqual(descriptor(channel)[4], 0x09000010)
            recovered = probe(transport())
            self.assertGreater(recovered[ENUMS["FP2_SLEEP_OBS_RAW_NONZERO"]], 0)
            self.assertEqual(recovered[ENUMS["FP2_SLEEP_OBS_RAW_PEAK_BIN"]], 19)
            self.assertEqual(word.in_dll(lib, "fp2_mss_sleep_stride_seen").value, 16)
            self.assertEqual(word.in_dll(lib, "fp2_mss_sleep_stride_repairs").value, 6)
            cc[0x1020 // 4] = 0
            self.assertEqual(probe(transport())[ENUMS["FP2_SLEEP_OBS_CUBE_NONZERO"]], 0)
            lib.test_detail_cloud(ctypes.create_string_buffer(bytes(0x48000)), details)
            report = (word * ENUMS["FP2_SLEEP_OBS_WORDS"])()
            lib.test_observation(report)
            self.assertEqual(
                report[ENUMS["FP2_SLEEP_OBS_SPECTRUM_NONFINITE"]], 121 * 187
            )

    def test_minute_sleep_path_packet_is_named_and_atomic(self):
        import io
        from tools.bench.cli import record_event
        from tools.bench.reports import SLEEP_PATH_FIELDS

        stream = io.StringIO()
        decoder = Decoder("sleep")
        for slot, name in SLEEP_PATH_FIELDS.items():
            record_event(
                stream,
                decoder,
                dict(
                    kind="log",
                    t=slot,
                    message=f"bench {slot:02x}={0x53504433 if name == 'magic' else slot:08x}",
                ),
                0,
            )
        rows = [json.loads(line) for line in stream.getvalue().splitlines()]
        named = [r for r in rows if r["kind"] == "sleep_path"]
        self.assertEqual(len(named), 1)
        self.assertEqual(named[0]["path"]["adc0"], 0x47)
        self.assertIsNone(decoder.latest_snapshot)

    def test_sleep_path_ids_do_not_consume_timing_capture_or_sensor_slots(self):
        from tools.bench.reports import (
            CAPTURE_FIELDS,
            SLEEP_PATH_FIELDS,
            SLEEP_SENSOR_FIELDS,
        )

        reserved = (
            set(range(8))
            | set(range(0x10, 0x10 + len(CAPTURE_FIELDS)))
            | {0x56}
            | set(range(0x60, 0x88))
            | set(SLEEP_SENSOR_FIELDS)
        )
        self.assertFalse(set(SLEEP_PATH_FIELDS) & reserved)

    def test_schemas_dispatch_by_magic_and_keep_fall_adc_separate(self):
        d = Decoder("fall")
        for frame in (10, 20, 30):
            snapshot(
                d,
                "fall",
                frame,
                input=400,
                infer=800,
                window_max=32000,
                range_fft_max=33000,
            )
        report = timing_report(d, app="fall", adc=True)
        self.assertEqual(report["stages"]["input"]["max_cycles"], 400)
        self.assertEqual(report["stages"]["infer"]["max_cycles"], 800)
        self.assertEqual(report["stages"]["range_fft_max"]["max_cycles"], 33000)
        self.assertEqual(report["lifetime"]["longest_cycles"], 2000000)
        self.assertTrue(
            report["budget_passed"] and report["caps_passed"] and report["cache_passed"]
        )
        with self.assertRaisesRegex(BenchError, "unknown timing magic"):
            snapshot(Decoder(), "fall", magic=0xDEADBEEF)
        with self.assertRaisesRegex(BenchError, "expected fall"):
            snapshot(Decoder("fall"), "normal")

    def test_sleep_sensor_snapshot_is_atomic_and_independent_of_dsp_frames(self):
        from tools.bench.reports import SLEEP_SENSOR_FIELDS

        d = Decoder("sleep")
        values = dict(
            magic=0x534C5035,
            step=7,
            rf=7,
            dpm=8,
            soc_hwa=0x1C0,
            hwa_control=15,
            stack_used=4624,
            stack_guard=1,
            dpm_status=0xFFFFFFFF,
            rf_tx_message=0x206,
            rf_rx_result=4,
            rf_error_status0=0x01400015,
            rf_async_count=2,
            rf_initial_calibration=0x1FF0,
            rf_event0_subblock=0x1004,
            uart_rx_bytes=600,
            uart_rx_errors=1,
            uart_last_errors=0x04000000,
        )
        for slot, name in SLEEP_SENSOR_FIELDS.items():
            d.ingest(
                dict(
                    kind="log",
                    t=slot,
                    message=f"bench {slot:02x}={values.get(name, 0):08x}",
                )
            )
        self.assertIsNone(d.latest_snapshot)
        self.assertEqual(d.sleep_sensor["stack_used"], 4624)
        self.assertEqual(d.sleep_sensor["dpm_status"], -1)
        self.assertEqual(d.sleep_sensor["rf_tx_message"], 0x206)
        self.assertEqual(d.sleep_sensor["uart_rx_errors"], 1)
        self.assertEqual(d.sleep_sensor["uart_last_errors"], 0x04000000)
        self.assertEqual(d.sleep_sensor["rf_error_status0"], 0x01400015)
        self.assertEqual(d.sleep_sensor["rf_initial_calibration"], 0x1FF0)
        self.assertEqual(d.sleep_sensor["rf_event0_subblock"], 0x1004)
        self.assertEqual(mode_observations(d, "sleep")["sensor"]["soc_hwa"], 0x1C0)
        previous = d.sleep_sensor
        d.ingest(dict(kind="log", t=200, message="bench 90=534c5031"))
        self.assertIs(d.sleep_sensor, previous)  # Partial packet never replaces it.

    def test_cumulative_overrun_and_exhaustion_cannot_hide_between_samples(self):
        for field in ("overruns", "exhausted_frames"):
            with self.subTest(field=field):
                d = Decoder()
                for frame in (10, 20, 30):
                    snapshot(d, "fall", frame, **{field: 1})
                report = timing_report(d, app="fall")
                self.assertFalse(
                    report["budget_passed"]
                    if field == "overruns"
                    else report["caps_passed"]
                )

    def test_sleep_reports_lifetime_classes_and_never_claims_adc_deadline(self):
        d = Decoder("sleep")
        for frame in (10, 20, 30):
            snapshot(d, "sleep", frame, cloud_max=700, fine_max=800, vital_max=900)
        report = timing_report(d, app="sleep")
        self.assertEqual(report["budget_cycles"], 38544000)
        self.assertEqual(report["lifetime"]["vital_max_cycles"], 900)
        self.assertEqual(report["stages"]["cloud_max"]["max_cycles"], 700)
        self.assertTrue(report["cache_passed"])
        with self.assertRaisesRegex(BenchError, "HWA"):
            timing_report(d, app="sleep", adc=True)
        self.assertIsNone(mode_observations(d, "sleep")["vitals"])
        raw = bytes((1, 0, 0, 72, 0, 100, 16, 0, 100, 1, 0, 2))
        d.ingest(
            dict(
                kind="log",
                t=1,
                message=f"Sleep packet: seq=1 generation=0 rx_ms=1 scene=9 record={raw.hex()} hr=withheld br=withheld",
            )
        )
        vitals = mode_observations(d, "sleep")["vitals"]
        self.assertEqual(
            (vitals["raw_heart_rate"], vitals["raw_breath_rate"], vitals["stage"]),
            (72, 16, 2),
        )
        self.assertIsNone(vitals["heart_rate"])
        self.assertEqual(vitals["heart_status"], "withheld")
        self.assertIsNone(mode_observations(d, "sleep")["latest"]["bed_presence"])

    def test_sleep_event_and_coarse_state_are_separate_report_fields(self):
        d = Decoder("sleep")
        for attribute, value in ((0x176, 1), (0x161, 2)):
            d.ingest(
                dict(
                    kind="log",
                    t=1,
                    message=f"Radar mode report: id={attribute:04x} type=00 value={value}",
                )
            )
        latest = mode_observations(d, "sleep")["latest"]
        self.assertEqual(latest["sleep_event"]["value"], 1)
        self.assertEqual(latest["state"]["value"], 2)
        d.ingest(
            dict(kind="log", t=2, message="Radar mode report: id=0176 type=00 value=2")
        )
        self.assertEqual(
            mode_observations(d, "sleep")["latest"]["sleep_event"]["value"], 2
        )

    def test_target_chunks_reassemble_only_complete_ordered_frames(self):
        d = Decoder()
        payload = bytes((1, 0x17, 6, 0, 57, 4)) + bytes(56)
        for offset in (0, 32):
            d.ingest(
                dict(
                    kind="log",
                    t=offset,
                    message=f"Radar mode targets: sequence=7 offset={offset} size=62 data={payload[offset : offset + 32].hex()}",
                )
            )
        self.assertEqual(d.target_reports[-1]["payload_hex"], payload.hex())
        d.ingest(
            dict(
                kind="log",
                t=1,
                message=f"Radar mode targets: sequence=8 offset=0 size=62 data={payload[:32].hex()}",
            )
        )
        d.ingest(
            dict(
                kind="log",
                t=2,
                message=f"Radar mode targets: sequence=8 offset=40 size=62 data={payload[40:].hex()}",
            )
        )
        self.assertEqual(len(d.target_reports), 1)
        self.assertEqual(d.target_report_gaps, 1)


class BuildModeTests(unittest.IsolatedAsyncioTestCase):
    async def test_real_manifest_flags_are_preserved_before_timing_flags(self):
        from tools.build.build import DEFAULTS

        for app in ("normal", "fall", "sleep"):
            with (
                self.subTest(app=app),
                tempfile.TemporaryDirectory(
                    dir=ROOT / ".tools", prefix="mode-build-"
                ) as name,
            ):
                output = Path(name)
                calls = []

                async def process(argv, timeout, **kwargs):
                    calls.append(list(map(str, argv)))
                    if "dss" in argv:
                        folder = Path(argv[argv.index("--output") + 1])
                        folder.mkdir()
                        (folder / "dss.map").write_text(
                            "L2 007e0000 00040000 00030000 00010000\nL3 20000000 000c0000 000b0000 00010000\nHSRAM 21080000 00008000 00001000 00007000\n007f0000 fp2_dss_bench\n"
                        )

                artifacts = Artifacts(types.SimpleNamespace(build_timeout=60), process)
                await artifacts.build(output, app=app, timing=True)
                self.assertEqual(len(calls), 2)
                self.assertNotIn("-DFP2_SLEEP_EMPTY_ROOM_CHECK", calls[0])
                if app == "sleep":
                    (output / "empty").mkdir()
                    await artifacts.build(
                        output / "empty", app=app, timing=True, empty_room_check=True
                    )
                    self.assertIn("-DFP2_SLEEP_EMPTY_ROOM_CHECK", calls[2])
                flags = shlex.split(
                    next(
                        token.split("=", 1)[1]
                        for token in calls[1]
                        if token.startswith("--cflags=")
                    )
                )
                defaults = [
                    f.format(gtrack=".tools/radar-gtrack")
                    for f in DEFAULTS["mss/" + app]["cflags"]
                ]
                self.assertEqual(flags[: len(defaults)], defaults)
                self.assertIn("-DFP2_RADAR_BENCH_DSS=0x7f0000u", flags)
                self.assertEqual("--layout" in calls[0], app == "normal")
                self.assertNotIn("-DFP2_RADAR_FALL_APP", flags if app != "fall" else [])

    async def test_sleep_adc_refuses_before_any_build(self):
        async def process(*args, **kwargs):
            raise AssertionError("must not build")

        with self.assertRaisesRegex(BenchError, "HWA"):
            await Artifacts(types.SimpleNamespace(build_timeout=60), process).build(
                ROOT / ".tools/unused", app="sleep", timing=True, adc=True
            )


class SleepPacketTests(unittest.TestCase):
    def test_masked_rates_preserve_raw_confidence_and_disconnects(self):
        d = Decoder("sleep")
        packet = "Sleep packet: seq=7 generation=12 rx_ms=100 scene=9 record=1300004600640f0064060502 hr=reported br=reported"
        d.ingest(dict(kind="log", t=1, utc="2026-12-10T10:00:00+00:00", message=packet))
        self.assertEqual((d.vitals["heart_rate"], d.vitals["breath_rate"]), (70, 15))
        self.assertEqual(d.vitals["utc"], "2026-12-10T10:00:00+00:00")
        d.ingest(
            dict(kind="log", t=2, message="Sleep validity: hr=withheld br=reported")
        )
        self.assertIsNone(d.vitals["heart_rate"])
        self.assertEqual(d.vitals["raw_heart_rate"], 70)
        d.ingest(dict(kind="disconnect", t=3))
        self.assertIsNone(d.vitals["breath_rate"])
        self.assertEqual(d.vitals["breath_status"], "unknown")
        self.assertEqual(d.vital_packets[0]["heart_rate"], 70)
        self.assertEqual(d.vital_packets[0]["heart_confidence"], 100)

    def test_vitals_report_without_timing_and_csv_preserves_timestamp(self):
        from tools.bench.reports import main
        import contextlib
        import io

        with tempfile.TemporaryDirectory() as name:
            log = Path(name) / "events.ndjson"
            csv = Path(name) / "vitals.csv"
            log.write_text(
                json.dumps(
                    dict(
                        kind="log",
                        t=1,
                        utc="2026-12-10T10:00:00+00:00",
                        message="Sleep packet: seq=7 generation=12 rx_ms=100 scene=9 record=1300004600320f0064060502 hr=withheld br=reported",
                    )
                )
                + "\n"
            )
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                code = main([str(log), "--app", "sleep", "--vitals", "--csv", str(csv)])
            self.assertEqual(code, 0)
            result = json.loads(out.getvalue())
            self.assertIsNone(result["packets"][0]["heart_rate"])
            self.assertEqual(result["packets"][0]["raw_heart_rate"], 70)
            self.assertIn("2026-12-10T10:00:00+00:00", csv.read_text())
