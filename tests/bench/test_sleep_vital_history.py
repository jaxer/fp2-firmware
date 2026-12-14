"""Isolated SVH1 recorder test. Only the transport is lossy."""

import ctypes as C
import os
from pathlib import Path
import struct
import subprocess
import tempfile
import unittest

from tests.support import require_gtrack
from tools.bench.vital_stream import FRAMES, GROUPS, PARTS, VitalStream
from tools.bench.word_stream import word_hash
from tools.build.fetch_radar_gtrack import DEFAULT_OUTPUT
from tools.build.source_paths import FirmwareSources


RECORDER = r"""
#define FP2_RADAR_BENCH 1
#define FP2_RADAR_SLEEP_APP 1
#define FP2_RADAR_BENCH_DSS 0x7ff440u
#define FP2_SLEEP_BENCH_VITALS 1
#include "mss_scia.h"
#include "mss_bench.h"
#include "sleep_vital_capture.h"

void capture(unsigned i,const uint32_t *cube,const Fp2RadarSleepRuntime *before,
             const Fp2RadarSleepRuntime *after,const Fp2MssSleepProcessFrame *proc,
             const Fp2MssSleepDspVitals *dsp,const Fp2MssSleepVitals *report){
    fp2_sleep_vital_input(cube,before);
    Fp2MssSleepSceneFrame frame={.frame_number=i,.vitals=dsp};
    Fp2MssSleepSceneResult result={.vital_input=*proc,.processed_target=proc->target.frame_number!=0};
    fp2_sleep_vital_result(&frame,&result,report,after);
}
void step(unsigned i){
    static uint32_t cube[VITAL_RANGES][576];
    Fp2RadarSleepRuntime a={0},b={0};
    a.range_bin[1]=i<=10 ? 15 : 11;
    b.range_bin[1]=i<10 ? 15 : 11;
    unsigned depth=i<=10 ? i : i-10;
    b.history_frames=depth>300 ? 300 : depth;
    for(unsigned r=0;r<VITAL_RANGES;++r)cube[r][0]=100*i+r;
    capture(i,cube[0],&a,&b,&(Fp2MssSleepProcessFrame){0},
            &(Fp2MssSleepDspVitals){0},&(Fp2MssSleepVitals){0});
}
int packet(uint32_t *chunk){
    if (!fp2_sleep_vital_packet(chunk)) return 0;
    uint32_t hash=fp2_sleep_stream_hash(chunk,2);
    for(unsigned j=3;j<10;++j)hash=(hash^chunk[j])*UINT32_C(16777619);
    chunk[2]=hash;
    return 1;
}
"""


def recorder(directory):
    lib = Path(directory) / "transport.so"
    subprocess.run(
        [
            os.environ.get("CC", "cc"),
            "-std=c11",
            "-O2",
            "-shared",
            "-fPIC",
            "-DGTRACK_3D",
            "-I" + str(DEFAULT_OUTPUT),
            *FirmwareSources().include_flags(),
            "-x",
            "c",
            "-",
            "-o",
            lib,
        ],
        input=RECORDER,
        check=True,
        text=True,
    )
    obj = C.CDLL(str(lib))
    obj.capture.argtypes = [C.c_uint] + [C.c_void_p] * 6
    return obj


def packets(obj):
    chunk = (C.c_uint32 * 10)()
    for _ in range(GROUPS * 9 * PARTS):
        if not obj.packet(chunk):
            raise AssertionError("recorder did not freeze a complete history")
        yield b"\x01\x17\x06\x00\x28" + bytes(chunk)


class VitalHistoryTests(unittest.TestCase):
    def test_paired_quiet_history_arms_once_and_recovers_missing_chunks(self):
        require_gtrack()
        from tools.bench.reports import Decoder

        source = RECORDER[: RECORDER.index('#include "sleep_vital_capture.h"')].replace(
            "#define FP2_SLEEP_BENCH_VITALS 1", "#define FP2_SLEEP_BENCH_PAIR 1"
        )
        source += r"""
#include "mss_sleep_pair.h"
void sample(unsigned frame) {
    Fp2DssIq16 iq[60];
    for (unsigned j=0;j<60;++j) iq[j]=(Fp2DssIq16){frame,j};
    Fp2RadarSleepRuntime runtime={.range_bin={0,15},.history_frames=300,.sleep_stage=2};
    static uint32_t cube[128*576];
    unsigned bin=frame>=1058 ? 32 : 16;
    const int tx1[]={11,7,10,6};
    for (unsigned j=0;j<4;++j) {
        cube[bin*576+4+j]=frame*10+j;
        if (bin==16) iq[36+tx1[j]]=(Fp2DssIq16){(j&1 ? -1 : 1)*(int)(frame*10+j),0};
    }
    fp2_sleep_tracker_sample(cube,frame>=1058 ? 1.999f : 1.f);
    fp2_sleep_quiet_sample(iq,&runtime);
}
""" + RECORDER[RECORDER.index("int packet(") :]
        with tempfile.TemporaryDirectory() as work:
            output = Path(work) / "quiet.so"
            subprocess.run(
                [
                    os.environ.get("CC", "cc"),
                    "-std=c11",
                    "-O2",
                    "-shared",
                    "-fPIC",
                    "-DGTRACK_3D",
                    "-I" + str(DEFAULT_OUTPUT),
                    *FirmwareSources().include_flags(),
                    "-x",
                    "c",
                    "-",
                    "-o",
                    output,
                ],
                input=source,
                check=True,
                text=True,
            )
            lib = C.CDLL(str(output))
            chunk = (C.c_uint32 * 10)()
            for frame in range(1, 501):
                lib.sample(frame)
            self.assertFalse(lib.packet(chunk))
            lib.fp2_sleep_quiet_arm()
            for frame in range(501, 2228):
                if frame == 701:
                    lib.fp2_sleep_quiet_arm()
                lib.sample(frame)
            self.assertFalse(lib.packet(chunk))
            lib.sample(2228)
            lib.sample(2229)
            decoder = Decoder("sleep")
            for n in range(216 * 9 * 10):
                self.assertEqual(lib.packet(chunk), 1)
                if (
                    chunk[1] // (1 if chunk[0] == decoder.tracker_stream.magic else 9)
                ) % 9 == 0:
                    continue
                payload = "0117060028" + bytes(chunk).hex()
                decoder.ingest(
                    dict(
                        kind="log",
                        t=n,
                        message=f"Radar mode targets: sequence=0 offset=0 size=45 data={payload}",
                    )
                )
            data, meta = decoder.quiet_stream.finish()
            self.assertEqual(
                (meta["first_frame"], meta["last_frame"], meta["recovered"]),
                (501, 2228, 216 * 9),
            )
            track, details = decoder.tracker_stream.finish(data)
            self.assertEqual(details["bins"], [16, 32])
            self.assertEqual(details["recovered"], 216)
            with self.assertRaisesRegex(ValueError, "does not match"):
                decoder.tracker_stream.finish(data[:-1] + bytes([data[-1] ^ 1]))
            decoder.tracker_stream.data[1][0] ^= 1
            with self.assertRaisesRegex(ValueError, "TX1 mismatch"):
                decoder.tracker_stream.finish(data)
            for i in range(1728):
                self.assertEqual(
                    struct.unpack_from("<4I", track, i * 28),
                    tuple((501 + i) * 10 + j for j in range(4)),
                )
                self.assertEqual(
                    struct.unpack_from("<hh", data, i * 252 + 59 * 4), (501 + i, 59)
                )
            from tests.radar.sleep import rehearsal

            path = Path(work) / "quiet-iq.bin"
            path.write_bytes(data)
            from tests.bench import desk_replay

            observer = Path(work) / "tracker-iq.bin"
            observer.write_bytes(track)
            result = desk_replay.audit(
                rehearsal.build(Path(work) / "replay.so"), path, tracker=observer
            )
            replay = result["cardiac"]
            self.assertTrue(result["reference_cold"][0]["cold_start"])
            self.assertAlmostEqual(
                result["reference_cold"][0]["breath_band_sum"],
                sum(result["reference_cold"][0]["breath_power"][1:20]),
                delta=0.01,
            )
            self.assertEqual([s["bin"] for s in result["spectra"]], [16, 32])
            self.assertEqual(
                {s["tracker"]["center"] for s in result["motion"] if "tracker" in s},
                {16, 32},
            )
            self.assertEqual(len(result["tracker"][0]["receivers"]), 4)
            self.assertEqual({s["center"] for s in result["tracker"]}, {16, 32})
            self.assertEqual(len(replay["updates"][0]["receivers"]), 4)
            self.assertEqual(replay["updates"][0]["frame"], 800)
            self.assertEqual(replay["updates"][-1]["frame"], 2224)
            self.assertEqual(replay["reports"], 0)
            from tests.bench import desk_report

            html = desk_report.render(result)
            count = len(result["tracker"]) + replay["windows"]
            self.assertEqual(html.count("<details>"), count)
            self.assertEqual(
                html.count("<svg ") + html.count("zero spectrum"), 4 * count
            )
            self.assertIn("Frame 800", html)
            self.assertNotIn("nan", html.lower())
            del decoder.quiet_stream.data[9]
            with self.assertRaisesRegex(ValueError, "incomplete"):
                decoder.quiet_stream.finish()

    def test_vote_report_distinguishes_evidence_from_agreement(self):
        from tests.bench.desk_report import decision, receiver_reason

        rx = dict(
            vote=False,
            usable=False,
            evidence=False,
            abrupt=9,
            harmonic=True,
            strongest=dict(phase_difference_degrees=61),
            fit=dict(half_amplitudes=[0.25, 0.4], power_ratio=8),
        )
        self.assertEqual(
            receiver_reason(rx), "steps, amplitude, power, phase, harmonic"
        )
        vote = dict(vote=True)
        self.assertEqual(receiver_reason(vote), "vote")
        row = dict(receivers=[rx, rx, rx, rx], stage=2, confidence=0, activity=0)
        self.assertEqual(decision(row), "no votes")
        row["receivers"][0] = vote
        self.assertEqual(decision(row), "one vote")
        row["receivers"][2] = vote
        self.assertEqual(decision(row), "no unique agreement")
        self.assertEqual(decision(dict(row, confidence=50)), "stability")
        self.assertEqual(
            decision(dict(row, confidence=50, activity=1)), "activity / stability"
        )
        self.assertEqual(decision(dict(row, confidence=100)), "confident")

    def test_wide_background_rejects_near_field_clutter_without_moving_the_gate(self):
        require_gtrack()
        import numpy as np
        from tests.bench import desk_replay
        from tests.radar.sleep import rehearsal

        constant = np.full((91, 4, 2), 2000, dtype="<i2")
        scores = desk_replay.residual(constant)
        self.assertEqual(scores["wide"], 0)
        self.assertGreater(scores["wrapped"], 0)
        with tempfile.TemporaryDirectory() as work:
            lib = rehearsal.build(Path(work) / "range.so")
            cube = np.zeros((128, 144, 4, 2), "<i2")
            step = float.fromhex("0x1.02db66p-4")

            def trace(function, clutter, motion):
                function.argtypes = [
                    C.c_void_p,
                    C.c_void_p,
                    C.c_float,
                    C.c_float,
                    C.c_bool,
                    C.c_int16,
                ]
                function.restype = C.c_int16
                state = C.create_string_buffer(8192)
                cube.fill(0)
                cube[4, 1, :, 0] = clutter
                result = []
                for frame in range(451):
                    cube[13, 1, :, 1] = motion if frame and frame % 90 == 0 else 0
                    result.append(
                        function(state, cube.ctypes.data, step, 1.0, False, 0)
                    )
                return result

            old = lib.fp2_dss_sleep_track_range
            wide = lib.fp2_dss_sleep_track_wide_range
            self.assertEqual(trace(old, 100, 150), trace(wide, 100, 150))
            self.assertEqual(trace(old, 2000, 150)[-1], 4)
            self.assertEqual(trace(wide, 2000, 150), [15] * 360 + [13] * 91)
            for iq in (-32768, 32767):
                self.assertEqual(trace(wide, iq, 0), [15] * 451)
                # The combined residual of four receivers must not wrap either.
                self.assertEqual(trace(wide, iq, 16384)[360], 13)

    def test_cardiac_near_field_clutter_through_uart(self):
        require_gtrack()
        from unittest.mock import patch
        from tests.radar.sleep import rehearsal

        original = rehearsal.cube

        def clutter(*args, **kwargs):
            cube, jitter = original(*args, **kwargs)
            cube[4, 1::3, :, 1] += 8100
            return cube, jitter

        with (
            tempfile.TemporaryDirectory() as work,
            patch.object(rehearsal, "cube", clutter),
        ):
            lib = rehearsal.build(Path(work) / "cardiac.so", cardiac=True)
            for scene, heart in [("desk", 51), ("desk", 0), ("empty", 0)]:
                run = rehearsal.run(
                    lib,
                    seconds=90,
                    scenario=scene,
                    heart_rate=heart,
                    heart_mm=0.3 if heart else 0.0,
                    breath_rate=16,
                )
                packets = [
                    row["vitals"]
                    for row in run["reports"]
                    if row["seconds"] >= 60 and "vitals" in row
                ]
                if scene == "empty":
                    self.assertFalse(packets)
                    self.assertIsNone(run["summary"]["first_acquisition_seconds"])
                    continue
                self.assertTrue(packets)
                for packet in packets:
                    self.assertEqual(packet["range_bin"], 19)
                    self.assertEqual(
                        (packet["breath"], packet["breath_confidence"]), (16, 100)
                    )
                    if heart:
                        self.assertEqual(packet["heart_confidence"], 100)
                        self.assertLessEqual(abs(packet["heart"] - heart), 1)
                    else:
                        self.assertNotEqual(packet["heart_confidence"], 100)

    def test_cardiac_pulse_and_negative_controls(self):
        require_gtrack()
        from tests.radar.sleep import grid, rehearsal

        with tempfile.TemporaryDirectory() as work:
            lib = rehearsal.build(Path(work) / "heart.so")
            for hr, harmonic, empty in (
                (51, 0, False),
                (0, 0, False),
                (0, 4, False),
                (0, 0, True),
            ):
                result = grid.run_case(
                    lib,
                    16,
                    hr,
                    1.2,
                    0.00015,
                    684330,
                    cardiac=True,
                    harmonic=harmonic,
                    empty=empty,
                )
                pulse = result["cardiac"]
                if hr:
                    self.assertGreaterEqual(pulse["reports"], 0.8 * result["updates"])
                    self.assertLess(pulse["max_error"], 1)
                else:
                    self.assertEqual(pulse["reports"], 0)

    def test_cardiac_preserves_breathing_through_classifier(self):
        require_gtrack()
        import numpy as np
        from tests.radar.sleep import rehearsal

        with tempfile.TemporaryDirectory() as work:

            def replay(cardiac):
                lib = rehearsal.build(
                    Path(work) / f"pulse-{cardiac}.so", cardiac=cardiac
                )
                return rehearsal.run(
                    lib, seconds=100, scenario="desk", heart_rate=51, breath_rate=16
                )

            old, new = replay(False), replay(True)
            np.testing.assert_array_equal(
                np.array(old["status"])[:, [5, 7]], np.array(new["status"])[:, [5, 7]]
            )
            pulses = []
            for a, b in zip(old["reports"], new["reports"], strict=True):
                if "vitals" in a:
                    for key in ("breath", "breath_confidence", "motion", "stage"):
                        self.assertEqual(a["vitals"][key], b["vitals"][key], key)
                    if b["vitals"]["heart_confidence"] == 100:
                        pulses.append(b["vitals"]["heart"])
            self.assertTrue(pulses)
            self.assertTrue(all(abs(p - 51) <= 1 for p in pulses), pulses)

    def test_round_trip(self):
        require_gtrack()
        with tempfile.TemporaryDirectory() as directory:
            obj = recorder(directory)
            for i in range(1, FRAMES):
                obj.step(i)
            self.assertFalse(obj.packet((C.c_uint32 * 10)()))
            obj.step(FRAMES)
            wire = list(packets(obj))
            decoder = VitalStream()
            for payload in reversed(wire):
                if struct.unpack_from("<I", payload, 9)[0] % (9 * PARTS) >= PARTS:
                    decoder.feed(payload)
            data, meta = decoder.finish()
            self.assertEqual(meta["changes"], [10])
            self.assertEqual(meta["recovered"], GROUPS * PARTS)
            self.assertEqual(struct.unpack_from("<I", data, 9 * 308)[0], 1013)
            self.assertEqual(struct.unpack_from("<I", data, FRAMES * 308)[0], 1009)
            # One missing row plus a bad parity chunk must not yield estimates.
            del decoder.data[8 * PARTS]
            decoder.feed(wire[0][:-1] + bytes([wire[0][-1] ^ 1]))
            self.assertEqual(decoder.corrupt, 1)
            with self.assertRaisesRegex(ValueError, "incomplete"):
                decoder.finish()
            for payload in packets(obj):
                decoder.feed(payload)
            self.assertEqual(decoder.finish()[0], data)
            words = list(struct.unpack_from("<10I", wire[0], 5))
            words[5] ^= 1
            words[2] = word_hash(words[:2] + words[3:])
            decoder.feed(wire[0][:5] + struct.pack("<10I", *words))
            with self.assertRaisesRegex(ValueError, "restart"):
                decoder.finish()
