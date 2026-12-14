"""Real C diagnostic transport, with packet loss only at the logging edge."""

import ctypes
import os
from pathlib import Path
import struct
import subprocess
import tempfile
import unittest
from tools.bench.reports import Decoder, ENUMS
from tools.bench.word_stream import WordStreams, word_hash
from tools.build.source_paths import FirmwareSources


ARM_STREAM_SOURCE = r"""
#define FP2_RADAR_BENCH 1
#define FP2_RADAR_SLEEP_APP 1
#define FP2_RADAR_BENCH_DSS 0x7ff440u
#include "mss_scia.h"
#include "mss_bench.h"
uint8_t output[50000][55];unsigned output_count,output_sizes[50000],output_ms[50000],current_ms;
uint32_t fp2_mss_sleep_fine_history_copies;
uint32_t fp2_mss_sleep_acquisition_words[FP2_SLEEP_STREAM_PATH_EXTRA_WORDS];
uint32_t fp2_mss_sleep_control_ms,fp2_mss_sleep_control_acks;
uint32_t fp2_mss_sleep_control_mask,fp2_mss_sleep_control_last;
void *memset(void *d,int v,size_t n){volatile uint8_t *a=d;for(size_t i=0;i<n;++i)a[i]=(uint8_t)v;return d;}
void *memcpy(void *d,const void *s,size_t n){uint8_t *a=d;const uint8_t *b=s;for(size_t i=0;i<n;++i)a[i]=b[i];return d;}
void fp2_mss_scia_queue(void *context,const uint8_t *frame,size_t n){
 (void)context;if(n<=55 && output_count<50000){
 memcpy(output[output_count],frame,n);output_sizes[output_count]=n;output_ms[output_count++]=current_ms;
 }
}
void setup(void){
 (void)fp2_mss_bench_report;
 volatile uint32_t *core=(volatile uint32_t*)0x577ff440u;
 for(unsigned i=0;i<FP2_SLEEP_DETAIL_BASE+2*FP2_SLEEP_DETAIL_WORDS;++i)core[i]=0;
 core[FP2_BENCH_SEQUENCE]=2;core[FP2_BENCH_MAGIC]=FP2_RADAR_BENCH_SLEEP_MAGIC;
 for(unsigned b=0;b<2;++b){volatile uint32_t *p=core+FP2_SLEEP_DETAIL_BASE+b*FP2_SLEEP_DETAIL_WORDS;
 for(unsigned i=0;i<FP2_SLEEP_DETAIL_WORDS;++i)p[i]=12345*i+999*b;
 p[0]=200+b;p[1]=1+b;p[2]=19;p[3]=0;p[4]=2;p[5]=0x3d816db3;p[6]=2;p[7]=0x53445031;
 }
 uint32_t path[44]={0x53504433,60000};
 volatile uint32_t *cc=(volatile uint32_t*)0x50010000u;
 static uint32_t history[0x48000/4];
 cc[0x4000/4+34*8+7]=24;history[0]=0x12345678;
 fp2_sleep_stream_capture_path(path,cc,history);
}
void run(void){static Fp2MssSciA uart;for(current_ms=2;current_ms<100000;current_ms+=2)fp2_mss_sleep_bench_detail(&uart,current_ms);}
"""


class SleepWordStreamTests(unittest.TestCase):
    def test_loss_duplicates_and_reordering_never_fill_missing_words(self):
        words = [i * 12345 for i in range(1200)]
        payload = words + [word_hash(words)]
        decoder = WordStreams(1200, 44)
        packets = [
            (half, ((3 << 11 | i) << 16) | ((word >> (16 * half)) & 65535))
            for i, word in enumerate(payload)
            for half in (0, 1)
        ]
        for i, (half, value) in enumerate(packets):
            if i % 7:
                self.assertIsNone(decoder.feed(0, value, half, i * 0.001))
        result = None
        for i, (half, value) in enumerate(reversed(packets)):
            row = decoder.feed(0, value, half, 10 + i * 0.001)
            if row is not None:
                result = row
        self.assertEqual(result, words)
        self.assertIsNone(decoder.feed(0, packets[0][1], 0, 20))

    def test_checksum_rejects_complete_but_corrupted_payload(self):
        words = list(range(44))
        payload = words + [word_hash(words)]
        payload[11] ^= 1
        decoder = WordStreams(1200, 44)
        for i, word in enumerate(payload):
            for half in (0, 1):
                self.assertIsNone(
                    decoder.feed(
                        2,
                        ((1 << 11 | i) << 16) | ((word >> (16 * half)) & 65535),
                        half,
                        1,
                    )
                )
        self.assertEqual(decoder.errors, 1)

    def test_c_sender_survives_snapshot_replacement_and_measured_style_packet_gaps(
        self,
    ):
        code = r"""
#define FP2_SLEEP_BENCH_SCALAR_STREAM 1
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "radar_bench.h"
static uint32_t fp2_mss_sleep_fine_history_copies;
static uint32_t fp2_mss_sleep_acquisition_words[FP2_SLEEP_STREAM_PATH_EXTRA_WORDS];
#define FP2_MSS_SLEEP_FINE_HISTORY_EDMA 0
static volatile uint32_t source_words[FP2_SLEEP_DETAIL_BASE+2*FP2_SLEEP_DETAIL_WORDS];
#define FP2_RADAR_BENCH_DSS ((uintptr_t)source_words-UINT32_C(0x57000000))
typedef int Fp2MssSciA;
static bool fp2_mss_sleep_control_quiet(uint32_t now) {(void)now;return false;}
static uint32_t values[100000],slots[100000],stamps[100000],count,now;
static bool fp2_mss_bench_room(const Fp2MssSciA *p,unsigned frames) {(void)p;(void)frames;return true;}
static void fp2_mss_bench_say(Fp2MssSciA *p,uint8_t id,uint32_t value) {
 (void)p;if(count<100000){slots[count]=id;values[count]=value;stamps[count++]=now;}
}
#include "mss_sleep_bench_stream.h"
void setup(void) {
 memset((void*)source_words,0,sizeof(source_words));
 source_words[FP2_BENCH_SEQUENCE]=2;source_words[FP2_BENCH_MAGIC]=FP2_RADAR_BENCH_SLEEP_MAGIC;
 for(unsigned bank=0;bank<2;++bank) {
  volatile uint32_t *p=source_words+FP2_SLEEP_DETAIL_BASE+bank*FP2_SLEEP_DETAIL_WORDS;
  for(unsigned i=0;i<FP2_SLEEP_DETAIL_WORDS;++i)p[i]=i*12345+bank*999;
  p[0]=200+bank;p[1]=1+bank;p[2]=19;p[3]=0;p[4]=2;p[5]=0x3d816db3;p[6]=2;p[7]=0x53445031;
 }
 uint32_t path[44]={0x53504433,60000};
 static uint32_t cc[0x6000/4],history[0x48000/4];
 cc[0x4000/4+34*8+7]=24;history[0]=0x12345678;
 fp2_sleep_stream_capture_path(path,cc,history);
}
void run(unsigned first,unsigned last) {
 for(now=first;now<last;now+=2)fp2_mss_sleep_bench_detail(0,now);
}
void replace_source(void) {
 for(unsigned bank=0;bank<2;++bank){
  volatile uint32_t *p=source_words+FP2_SLEEP_DETAIL_BASE+bank*FP2_SLEEP_DETAIL_WORDS;
  p[0]+=400;for(unsigned i=20;i<FP2_SLEEP_DETAIL_WORDS;++i)p[i]=0x12345678;
 }
}
unsigned size(void){return count;}
const uint32_t *get_values(void){return values;}
const uint32_t *get_slots(void){return slots;}
const uint32_t *get_stamps(void){return stamps;}
unsigned ram_bytes(void){return sizeof(fp2_sleep_stream)+sizeof(fp2_sleep_stream_path);}
"""
        with tempfile.TemporaryDirectory() as work:
            work = Path(work)
            src = work / "stream.c"
            src.write_text(code)
            library = work / "stream.so"
            subprocess.run(
                [
                    os.environ.get("CC", "cc"),
                    "-std=c11",
                    "-O2",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-fPIC",
                    "-shared",
                    *FirmwareSources().include_flags(),
                    str(src),
                    "-o",
                    str(library),
                ],
                check=True,
            )
            lib = ctypes.CDLL(str(library))
            lib.setup()
            lib.run(2, 800)
            lib.replace_source()
            lib.run(800, 100000)
            arrays = []
            for name in ("slots", "values", "stamps"):
                fn = getattr(lib, "get_" + name)
                fn.restype = ctypes.POINTER(ctypes.c_uint32)
                arrays.append(fn())
            slots, values, stamps = arrays
            decoder = Decoder("sleep")
            first_complete = {}
            # Missing and reordered whole scalar packets, as observed in the
            # real log; no generated payload enters a real device or recording.
            packets = [
                (slots[i], values[i], stamps[i] / 1000)
                for i in range(lib.size())
                if i % 5 and not 13000 < i < 13500
            ]
            for i in range(0, len(packets), 3):
                for slot, value, stamp in reversed(packets[i : i + 3]):
                    decoder.ingest(
                        dict(
                            kind="log", t=stamp, message=f"bench {slot:02x}={value:08x}"
                        )
                    )
                    for row in decoder.sleep_details:
                        first_complete.setdefault(row["frame"], stamp)
            self.assertEqual(
                {row["frame"] for row in decoder.sleep_details}, {200, 201}
            )
            self.assertLess(max(first_complete.values()), 60)
            for row in decoder.sleep_details:
                self.assertEqual(row["transport"], "indexed_words_fnv32")
                bank = row["frame"] - 200
                self.assertEqual(
                    row["words"][248:824],
                    [i * 12345 + bank * 999 for i in range(248, 824)],
                )
            self.assertEqual(decoder.sleep_path["uptime_ms"], 60000)
            self.assertEqual(decoder.sleep_path["fine_copy7"], 24)
            self.assertEqual(decoder.sleep_path["fine_l3_head"], 0x12345678)
            self.assertLess(lib.ram_bytes(), 10000)

    def test_v1_path_length_survives_extended_acquisition_format(self):

        words = [0] * ENUMS["FP2_SLEEP_STREAM_PATH_V1_WORDS"]
        words[0] = 0x53504433
        words[1] = 123
        decoder = Decoder("sleep")
        for i, word in enumerate(words + [word_hash(words)]):
            for half in (0, 1):
                value = (((1 << 11) | i) << 16) | ((word >> (16 * half)) & 65535)
                decoder.ingest(
                    dict(
                        kind="log", t=i, message=f"bench {0x38 + half:02x}={value:08x}"
                    )
                )
        self.assertEqual(decoder.sleep_path["uptime_ms"], 123)
        self.assertNotIn("acquisition", decoder.sleep_path)

    def test_expired_epoch_is_not_spliced_into_a_new_capture(self):
        decoder = WordStreams(1200, 44)
        decoder.feed(0, (1 << 27) | 123, 0, 0)
        decoder.feed(0, (1 << 27) | (1 << 16) | 456, 0, 601)
        self.assertEqual(decoder.pending[(0, 1)]["count"], 1)

    def test_arm_uart_sender_uses_the_real_dss_alias_and_survives_log_loss(self):
        self.check_arm_sender(False)

    def test_arm_scalar_uart_sender_is_decodable(self):
        self.check_arm_sender(True)

    def check_arm_sender(self, scalar):
        import shutil
        from tools.build.build import prefix
        from tools.device.uart_frames import modbus_crc
        from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_HOOK_MEM_READ
        from unicorn import arm_const as arm

        compiler = prefix("arm") + "gcc"
        if not shutil.which(compiler):
            self.skipTest("ARM compiler absent; run project.py toolchains")
        with tempfile.TemporaryDirectory() as work:
            work = Path(work)
            src = work / "stream.c"
            src.write_text(ARM_STREAM_SOURCE)
            elf = work / "stream.elf"
            subprocess.run(
                [
                    compiler,
                    "-std=c11",
                    "-O2",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-mcpu=cortex-r4f",
                    "-mthumb",
                    "-mfloat-abi=hard",
                    "-ffreestanding",
                    "-fno-builtin",
                    "-nostdlib",
                    *(["-DFP2_SLEEP_BENCH_SCALAR_STREAM"] if scalar else []),
                    *FirmwareSources().include_flags(),
                    "-Wl,-Ttext=0x10000,-e,setup",
                    str(src),
                    "-o",
                    str(elf),
                ],
                check=True,
            )
            symbols = {
                parts[2]: int(parts[0], 16)
                for line in subprocess.check_output(
                    [prefix("arm") + "nm", str(elf)], text=True
                ).splitlines()
                if len(parts := line.split()) == 3
            }
            cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
            cpu.reg_write(arm.UC_ARM_REG_C1_C0_2, 0xF << 20)
            cpu.reg_write(arm.UC_ARM_REG_FPEXC, 1 << 30)
            cpu.mem_map(0, 0x800000)
            cpu.mem_map(0x577FF000, 0x4000)
            cpu.mem_map(0x50010000, 0x6000)

            def reserved_read(_cpu, _access, address, *_):
                self.fail(
                    f"diagnostic read of reserved IWR6843 TPCC register {address:#x}"
                )

            cpu.hook_add(
                UC_HOOK_MEM_READ, reserved_read, begin=0x50010100, end=0x500101FF
            )
            data = elf.read_bytes()
            header = struct.unpack_from("<16sHHIIIIIHHHHHH", data)
            for i in range(header[10]):
                kind, off, vaddr, paddr, size, memsize, flags, align = (
                    struct.unpack_from("<8I", data, header[5] + i * header[9])
                )
                if kind == 1:
                    cpu.mem_write(vaddr, data[off : off + size])
            for name in ("setup", "run"):
                cpu.reg_write(arm.UC_ARM_REG_SP, 0x7FF000)
                cpu.reg_write(arm.UC_ARM_REG_LR, 0x600001)
                cpu.emu_start(symbols[name] | 1, 0x600000, count=100000000)
                self.assertEqual(cpu.reg_read(arm.UC_ARM_REG_PC), 0x600000)
            count = struct.unpack("<I", cpu.mem_read(symbols["output_count"], 4))[0]
            raw = bytes(cpu.mem_read(symbols["output"], count * 55))
            sizes = struct.unpack(
                "<" + "I" * count, cpu.mem_read(symbols["output_sizes"], count * 4)
            )
            stamps = struct.unpack(
                "<" + "I" * count, cpu.mem_read(symbols["output_ms"], count * 4)
            )
            from tools.bench.trial_model import Trial

            with Trial() as native:
                if not scalar:
                    old = bytearray(raw[: sizes[0]])
                    old[9] = 0x59
                    old[-2:] = modbus_crc(old[:-2]).to_bytes(2, "little")
                    with self.assertRaisesRegex(ValueError, "installed ESP32 logger"):
                        native.diagnostic_log(bytes(old))
                    broken = bytearray(raw[8 : sizes[0] - 2])
                    broken[-1] ^= 1
                    rejected = Decoder("sleep")
                    rejected.sleep_binary_chunk(bytes(broken), 0)
                    self.assertEqual(rejected.sleep_word_stream.errors, 1)
                    self.assertFalse(rejected.sleep_details)
                    self.assertIsNone(rejected.sleep_path)
                for period in (5, 2):
                    decoder = Decoder("sleep")
                    first_complete = {}
                    packets = []
                    for i, size in enumerate(sizes):
                        wire = raw[55 * i : 55 * i + size]
                        self.assertEqual(
                            modbus_crc(wire[:-2]), int.from_bytes(wire[-2:], "little")
                        )
                        if not scalar:
                            self.assertTrue(
                                native.diagnostic_leaves_targets_unchanged(wire)
                            )
                        # Periodic loss plus a one-second API/logging outage;
                        # no source data is filled, interpolated or invented.
                        if i % period == 0 or 10000 < stamps[i] < 11000:
                            continue
                        if scalar:
                            slot = wire[9]
                            value = int.from_bytes(wire[11:15], "big")
                            line = f"bench {slot:02x}={value:08x}"
                        else:
                            payload = wire[8:-2]
                            self.assertEqual(payload[:3], b"\x01\x17\x06")
                            self.assertLessEqual(len(payload), 48)
                            line = native.diagnostic_log(wire)
                        packets.append((stamps[i] / 1000, line))
                    for i in range(0, len(packets), 3):
                        for stamp, line in reversed(packets[i : i + 3]):
                            decoder.ingest(dict(kind="log", t=stamp, message=line))
                            for row in decoder.sleep_details:
                                first_complete.setdefault(row["frame"], stamp)
                    self.assertEqual(
                        {row["frame"] for row in decoder.sleep_details}, {200, 201}
                    )
                    self.assertEqual(decoder.sleep_path["uptime_ms"], 60000)
                    self.assertEqual(decoder.sleep_path["fine_copy7"], 24)
                    self.assertEqual(decoder.sleep_path["fine_l3_head"], 0x12345678)
                    self.assertIsNone(decoder.sleep_path["edma_map33"])
                    self.assertIsNone(decoder.sleep_path["edma_map34"])
                    if not scalar:
                        self.assertIn("acquisition", decoder.sleep_path)
                        self.assertLess(decoder.sleep_path["t"], 45)
                    if not scalar:
                        self.assertLess(max(first_complete.values()), 25)
                        self.assertEqual(len(decoder.target_reports), 0)
                        for row in decoder.sleep_details:
                            self.assertEqual(row["transport"], "octets_words_fnv32")
                            bank = row["frame"] - 200
                            self.assertEqual(
                                row["words"][248:824],
                                [i * 12345 + bank * 999 for i in range(248, 824)],
                            )
