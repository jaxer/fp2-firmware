"""Decode the shared C telemetry contract and distinguish observations from claims."""

from collections import deque
import math
from pathlib import Path
import re
import statistics
from .profile import BenchError

HEADER = (
    Path(__file__).resolve().parents[2] / "radar/platform/iwr6843/common/radar_bench.h"
)
_names = re.search(r"enum\s*\{(.*?)\};", HEADER.read_text(), re.S)[1]
SLOTS = [
    name.removeprefix("FP2_BENCH_").lower()
    for name in re.findall(r"FP2_BENCH_[A-Z_]+", _names)
]
assert SLOTS.pop() == "words" and len(SLOTS) == 40
MAGIC = int(
    re.search(
        r"FP2_RADAR_BENCH_MAGIC UINT32_C\((0x[0-9a-fA-F]+)\)", HEADER.read_text()
    )[1],
    16,
)
HEADER_TEXT = HEADER.read_text()
MAGICS = {
    "normal": MAGIC,
    **{
        app: int(
            re.search(
                r"FP2_RADAR_BENCH_"
                + app.upper()
                + r"_MAGIC UINT32_C\((0x[0-9a-fA-F]+)\)",
                HEADER_TEXT,
            )[1],
            16,
        )
        for app in ("fall", "sleep")
    },
}
EXPECTED_FPS = {"normal": 10.0, "fall": 10.0, "sleep": 1000 / 70}


def frame_tolerance(app, configured):
    return (
        0.03
        if app == "sleep"
        else configured
        if app == "normal"
        else min(0.02, configured)
    )


def enum_values(text=HEADER_TEXT):
    text = re.sub(r"/\*.*?\*/|//[^\n]*", "", text, flags=re.S)
    values = {}
    for block in re.findall(r"enum\s*\{(.*?)\};", text, re.S):
        value = -1
        for token in block.split(","):
            token = token.strip()
            if not token:
                continue
            parts = token.split("=")
            name = parts[0].strip()
            if len(parts) == 2:
                rhs = parts[1].strip()
                value = values[rhs] if rhs in values else int(rhs, 0)
            else:
                value += 1
            values[name] = value
    return values


ENUMS = enum_values()
SLEEP_SENSOR_FIELDS = {
    value: name.removeprefix("FP2_SLEEP_STATUS_").lower()
    for name, value in ENUMS.items()
    if name.startswith("FP2_SLEEP_STATUS_") and name != "FP2_SLEEP_STATUS_END"
}
ROOT = Path(__file__).resolve().parents[2]
ATTRIBUTES = enum_values(
    (ROOT / "contracts/radar_host/normal_attributes.h").read_text()
)
SCENES = {
    name.lower(): int(value)
    for name, value in re.findall(
        r"FP2_RADAR_SCENE_(NORMAL|FALL|SLEEP) = (\d+)",
        (ROOT / "radar/perception/reporting/host_link.h").read_text(),
    )
}

SCHEMAS = {"normal": SLOTS}
for app in ("fall", "sleep"):
    names = [*SLOTS[:13], *[f"unused_{i}" for i in range(13, 40)]]
    for prefix in ("FP2_MODE_", "FP2_" + app.upper() + "_BENCH_"):
        for name, value in ENUMS.items():
            if name.startswith(prefix) and 13 <= value < 40:
                names[value] = name.removeprefix(prefix).lower()
    if app == "fall":
        names[13:15] = SLOTS[13:15]
        names[34] = "exhausted_frames"
    else:
        names[7] = "vital_frames"
        names[10:13] = ["handoff", "observation", "flush"]
    SCHEMAS[app] = names
BUDGETS = {
    "normal": 49632000,
    **{
        app: int(
            re.search(
                r"FP2_BENCH_" + app.upper() + r"_BUDGET_CYCLES UINT32_C\((\d+)\)",
                HEADER_TEXT,
            )[1]
        )
        for app in ("fall", "sleep")
    },
}


REPORT_MS = int(re.search(r"FP2_RADAR_BENCH_REPORT_MS (\d+)", HEADER.read_text())[1])
BENCH_LINE = re.compile(r"\bbench\s+([0-9a-fA-F]{2})=([0-9a-fA-F]{1,8})\b")
HEALTH_LINE = re.compile(r"Release reply: command=(\d+) generation=(\d+) frames=(\d+)")
CYCLE_SLOTS = [3, *range(10, 33)]
PARENTS = {
    "total",
    "dynamic_map",
    "dynamic_detect",
    "static_map",
    "static_detect",
    "extra_map",
    "extra_detect",
}
CAPTURE_FIELDS = (
    "boots",
    "track_births",
    "presence_rises",
    "zone_changes",
    "captures_taken",
    "skipped_full",
    "skipped_busy",
    "capture_failures",
    "last_frame",
    "event_frame",
    "pending_events",
    "last_raw_frame",
    "counter_journal_failed",
    "capture_boot_confirmed",
    "compact_records_this_boot",
    "spaced_events_this_boot",
)


SLEEP_PATH_FIELDS = {
    v: k.removeprefix("FP2_SLEEP_PATH_").lower()
    for k, v in ENUMS.items()
    if k.startswith("FP2_SLEEP_PATH_") and k != "FP2_SLEEP_PATH_END"
}


class Decoder:
    def __init__(self, app=None):
        if app is not None and app not in SCHEMAS:
            raise BenchError("unknown application " + str(app), 2)
        self.app = app
        self.begin_boot()

    def begin_boot(self):
        """Start a new measurement after an intentional hardware reset.

        Lifetime counters, fragment assembly and duplicate suppression all
        belong to one boot. Keep the same decoder for the API callbacks.
        Never clear evidence on a dropped sample or spontaneous restart.
        """
        self.mode_reports = {}
        self.vitals = None
        self.vital_packets = deque(maxlen=16384)
        self.vital_packets_total = 0
        self.target_reports = deque(maxlen=4096)
        self.target_pending = None
        self.target_report_gaps = 0
        self.reset_reports = []
        self.pending = {}
        self.last = None
        self.latest_snapshot = None
        from .sleep_pair import GateStream

        self.sleep_gates = GateStream()
        self.sleep_pair = None
        self.sleep_pair_since = None
        self.sleep_path = None
        self.sleep_controls = {}
        self.sleep_path_pending = {}
        self.sleep_sensor = None
        from .word_stream import WordStreams

        self.sleep_word_stream = WordStreams(
            ENUMS["FP2_SLEEP_DETAIL_WORDS"],
            ENUMS["FP2_SLEEP_STREAM_PATH_WORDS"],
            {2: {0x53504433: ENUMS["FP2_SLEEP_STREAM_PATH_V1_WORDS"]}},
        )
        from .vital_stream import VitalStream, QuietStream, TrackerStream

        self.quiet_stream = QuietStream()
        self.tracker_stream = TrackerStream()
        self.vital_stream = VitalStream()
        self.sleep_details = deque(maxlen=8)
        self.sleep_exhausted_frames = 0
        self.sleep_sensor_pending = {}
        self.samples = deque(maxlen=4096)
        self.counters = deque(maxlen=4096)
        self.health = deque(maxlen=4096)
        self.capture = {}
        self.capture_counters = {}
        self.restarts = []

    def invalidate_vitals(self, stamp):
        if self.vitals:
            self.vitals.update(
                heart_rate=None,
                breath_rate=None,
                heart_status="unknown",
                breath_status="unknown",
                status_t=stamp,
            )

    def target_chunk(self, stamp, sequence, offset, size, data):
        sequence, offset, size = map(int, (sequence, offset, size))
        if offset == 0:
            if self.target_pending:
                self.target_report_gaps += 1
            self.target_pending = dict(
                sequence=sequence, size=size, payload=bytearray()
            )
        pending = self.target_pending
        try:
            chunk = bytes.fromhex(data)
        except ValueError:
            chunk = b""
        if (
            not pending
            or not 0 <= sequence <= 255
            or not 6 <= size <= 512
            or (pending["sequence"], pending["size"], len(pending["payload"]))
            != (sequence, size, offset)
            or not chunk
            or len(chunk) > 48
            or offset + len(chunk) > size
        ):
            self.target_report_gaps += 1
            self.target_pending = None
            return
        pending["payload"].extend(chunk)
        if len(pending["payload"]) == size:
            payload = bytes(pending["payload"])
            self.target_pending = None
            if payload[:3] == b"\x01\x17\x06" and payload[5:9] == b"SQB1":
                self.sleep_binary_chunk(payload, stamp)
            elif payload[:9] == b"\x01\x17\x06\x00\x28SGA1" and len(payload) == 45:
                self.sleep_gates.feed(payload, stamp)
            elif (
                payload[5:9] in (b"SVP1", b"SVP2")
                and payload[:5] == bytes.fromhex("0117060028")
                and len(payload) == 45
            ):
                from .sleep_pair import decode, eligible

                row = decode(payload, stamp)
                if not eligible(row):
                    self.sleep_pair_since = None
                elif (
                    self.sleep_pair_since is None
                    or stamp - self.sleep_pair["t"] > 3
                    or row["frame"] <= self.sleep_pair["frame"]
                ):
                    self.sleep_pair_since = stamp
                self.sleep_pair = row
            elif payload[:3] == b"\x01\x17\x06" and payload[5:9] == b"SVH1":
                self.vital_stream.feed(payload)
            elif payload[:3] == b"\x01\x17\x06" and payload[5:9] == b"SVQ1":
                self.quiet_stream.feed(payload)
            elif payload[:3] == b"\x01\x17\x06" and payload[5:9] == b"SVT1":
                self.tracker_stream.feed(payload)
            else:
                self.target_reports.append(
                    dict(t=stamp, sequence=sequence, payload_hex=payload.hex())
                )

    def sleep_binary_chunk(self, payload, stamp):
        """Existing ESP32 octet log; validate both chunk and immutable-record hashes."""
        import struct
        from .word_stream import word_hash

        raw = payload[5:]
        if (
            len(payload) != 5 + int.from_bytes(payload[3:5], "big")
            or not 16 <= len(raw) <= 40
            or len(raw) % 4
        ):
            return
        magic, tag, checksum, *words = struct.unpack("<" + "I" * (len(raw) // 4), raw)
        offset = tag & 2047
        count = (tag >> 11) & 7
        epoch = (tag >> 14) & 31
        kind = (tag >> 19) & 3
        if (
            magic != 0x31425153
            or tag >> 21
            or kind > 2
            or count != len(words)
            or not count
        ):
            return
        if word_hash([magic, tag, *words]) != checksum:
            self.sleep_word_stream.errors += 1
            return
        if offset + count > self.sleep_word_stream.sizes[kind] + 1:
            return
        for i, word in enumerate(words):
            for half in (0, 1):
                value = (((epoch << 11) | (offset + i)) << 16) | (
                    (word >> (16 * half)) & 65535
                )
                data = self.sleep_word_stream.feed(kind, value, half, stamp)
                if data is not None:
                    self.complete_sleep_words(kind, data, stamp, "octets_words_fnv32")

    def complete_sleep_words(self, kind, data, stamp, transport):
        if kind == 2:
            if data[0] in (0x53504433, 0x53504434):
                extras = [
                    *[f"fine_trigger{i}" for i in range(8)],
                    *[f"fine_copy{i}" for i in range(8)],
                    "edma_er_high",
                    "edma_eer_high",
                    "edma_ser_high",
                    "edma_emr_high",
                    "edma_ccerr",
                    "edma_cccfg",
                    "edma_map33",
                    "edma_map34",
                    "fine_l3_head",
                    "fine_l3_ref_first",
                    "fine_l3_ref_last",
                    "fine_copy_shadow_dst",
                    "fine_history_copies",
                    "fine_history_edma",
                ]
                self.sleep_path = dict(
                    zip([*SLEEP_PATH_FIELDS.values(), *extras], data),
                    t=stamp,
                    transport=transport,
                )
                if (
                    data[0] == 0x53504434
                    and len(data) == ENUMS["FP2_SLEEP_STREAM_PATH_WORDS"]
                ):

                    def receiver(offset):
                        result = []
                        for rx in range(4):
                            words = data[offset + 11 * rx : offset + 11 * rx + 11]
                            if words[9] > 96 or words[10] > 95:
                                result.append(
                                    dict(
                                        samples_hex=None,
                                        hash=None,
                                        nonzero=None,
                                        changes=None,
                                    )
                                )
                            else:
                                result.append(
                                    dict(
                                        samples_hex="".join(
                                            v.to_bytes(4, "little").hex()
                                            for v in words[:8]
                                        ),
                                        hash=words[8],
                                        nonzero=words[9],
                                        changes=words[10],
                                    )
                                )
                        return result

                    def at(name):
                        return ENUMS["FP2_SLEEP_STREAM_PATH_" + name]

                    self.sleep_path["acquisition"] = dict(
                        input_dma=data[at("INPUT_DMA") : at("INPUT_DMA") + 8],
                        input_shadow=data[at("INPUT_DMA") + 8 : at("INPUT_DMA") + 16],
                        pong_fft=data[at("PONG_FFT") : at("PONG_FFT") + 8],
                        adc=receiver(at("ADC")),
                        ping=receiver(at("PING")),
                        pong=receiver(at("PONG")),
                        output_bins={
                            str(r): data[
                                at("FFT_BINS") + 8 * i : at("FFT_BINS") + 8 * i + 8
                            ]
                            for i, r in enumerate((0, 19, 32))
                        },
                        l3_bins={
                            str(r): data[
                                at("L3_BINS") + 8 * i : at("L3_BINS") + 8 * i + 8
                            ]
                            for i, r in enumerate((0, 19, 32))
                        },
                    )
                if self.sleep_path.get("edma_cccfg", 0) & (1 << 24) == 0:
                    self.sleep_path["edma_map33"] = self.sleep_path["edma_map34"] = None
        else:
            self.sleep_detail_record(data, kind, stamp, transport)

    def sleep_detail_record(self, data, bank, stamp, transport):
        import struct

        if (
            data[7] != 0x53445031
            or not data[0]
            or data[1] != bank + 1
            or not 0 <= data[2] < 128
        ):
            return
        frame = data[0]

        def floating(word):
            x = struct.unpack("<f", struct.pack("<I", word))[0]
            return x if math.isfinite(x) else None

        def array(start, count):
            return [floating(x) for x in data[start : start + count]]

        def at(name):
            return ENUMS["FP2_SLEEP_DETAIL_" + name]

        stats = {
            name.removeprefix("FP2_SLEEP_DETAIL_").lower(): data[index]
            for name, index in ENUMS.items()
            if name.startswith("FP2_SLEEP_DETAIL_") and 8 <= index < 20
        }
        for name in ("candidate_power", "candidate_noise"):
            stats[name + "_bits"] = stats[name]
            stats[name] = floating(stats[name])
        self.sleep_details.append(
            dict(
                t=stamp,
                frame=frame,
                frame_class=data[1],
                frame_kind="fine" if bank else "cloud",
                range_bin=data[2],
                positive_phase=data[3],
                negative_phase=data[4],
                range_step=floating(data[5]),
                stationary_bins=data[6],
                raw_power=array(at("RAW_POWER"), 64),
                input_power=[None] * 3 + array(at("INPUT_POWER") + 3, 61),
                conditioned_power=[None] * 3 + array(at("CONDITION_POWER") + 3, 61),
                lane_nonzero=data[at("LANES") : at("LANES") + 12],
                calibration=array(at("CALIBRATION"), 24),
                raw_iq_hex=struct.pack("<576I", *data[at("IQ") : at("IQ") + 576]).hex(),
                spectrum=array(at("POWER"), 187),
                range_noise=array(at("NOISE"), 187),
                coarse_cycles=data[at("COARSE_CYCLES")],
                cfar_cycles=data[at("CFAR_CYCLES")],
                cfar=stats,
                words=data,
                transport=transport,
            )
        )

    def ingest(self, event):
        if event.get("kind") == "disconnect":
            self.invalidate_vitals(event.get("t"))
        if event.get("kind") != "log":
            return
        text, stamp = event["message"], event["t"]
        health = HEALTH_LINE.search(text)
        if health:
            command, generation, frames = map(int, health.groups())
            self.health.append(
                dict(t=stamp, command=command, generation=generation, frames=frames)
            )
        validity = re.search(r"Sleep validity: hr=(\w+) br=(\w+)", text)
        if validity and self.vitals:
            self.vitals.update(
                heart_status=validity[1], breath_status=validity[2], status_t=stamp
            )
            self.vitals["heart_rate"] = (
                self.vitals["raw_heart_rate"] if validity[1] == "reported" else None
            )
            self.vitals["breath_rate"] = (
                self.vitals["raw_breath_rate"] if validity[2] == "reported" else None
            )
        packet = re.search(
            r"Sleep packet: seq=(\d+) generation=(\d+) rx_ms=(\d+) scene=(-?\d+) record=([0-9a-fA-F]{24}) hr=(\w+) br=(\w+)",
            text,
        )
        if packet:
            raw = bytes.fromhex(packet[5])
            hr, br = packet[6], packet[7]
            self.vitals = dict(
                t=stamp,
                utc=event.get("utc"),
                sequence=int(packet[1]),
                generation=int(packet[2]),
                rx_ms=int(packet[3]),
                scene=int(packet[4]),
                record_hex=raw.hex(),
                range_bin=raw[0],
                raw_heart_rate=raw[3],
                raw_breath_rate=raw[6],
                heart_rate=raw[3] if hr == "reported" else None,
                breath_rate=raw[6] if br == "reported" else None,
                heart_confidence=raw[5],
                breath_confidence=raw[8],
                heart_status=hr,
                breath_status=br,
                count=raw[9],
                motion=raw[10],
                stage=raw[11],
            )
            self.vital_packets.append(dict(self.vitals))
            self.vital_packets_total += 1
        targets = re.search(
            r"Radar mode targets: sequence=(\d+) offset=(\d+) size=(\d+) data=([0-9a-fA-F]+)",
            text,
        )
        if targets:
            self.target_chunk(stamp, *targets.groups())
        if "reset" in text.lower() or "Boot partition:" in text:
            self.reset_reports.append(dict(t=stamp, message=text))
        mode_report = re.search(
            r"Radar mode report: id=([0-9a-fA-F]+) type=([0-9a-fA-F]+) value=(\d+)",
            text,
        )
        if mode_report:
            attribute, tag, value = mode_report.groups()
            self.mode_reports[int(attribute, 16)] = dict(
                t=stamp, type=int(tag, 16), value=int(value)
            )
        match = BENCH_LINE.search(text)
        if not match:
            return
        slot, value = (int(x, 16) for x in match.groups())
        if slot == 0x3A:
            self.sleep_controls = dict(
                t=stamp,
                acks=value >> 16,
                mask=(value >> 8) & 127,
                last_attribute=(0x100 | (value & 255)) if value >> 16 else None,
            )
            return
        if slot in (
            0x38,
            0x39,
            0x3C,
            0x3D,
            0x3E,
            0x3F,
            0x5A,
            0x5B,
            0x5C,
            0x5D,
            0x5E,
            0x5F,
        ):
            kind = (
                (slot - 0x5A) // 2
                if slot >= 0x5A
                else (2 if slot < 0x3C else (slot - 0x3C) // 2)
            )
            data = self.sleep_word_stream.feed(kind, value, slot & 1, stamp)
            if data is not None:
                self.complete_sleep_words(kind, data, stamp, "indexed_words_fnv32")
            return
        if slot in SLEEP_PATH_FIELDS:
            if slot == ENUMS["FP2_SLEEP_PATH_MAGIC"]:
                self.sleep_path_pending = {}
            self.sleep_path_pending[SLEEP_PATH_FIELDS[slot]] = value
            magic = self.sleep_path_pending.get("magic")
            end = ENUMS["FP2_SLEEP_PATH_END"] - 1
            if slot == end:
                if len(self.sleep_path_pending) == len(SLEEP_PATH_FIELDS) and magic in (
                    0x53504433,
                    0x53504434,
                ):
                    self.sleep_path = dict(self.sleep_path_pending, t=stamp)
                self.sleep_path_pending = {}
            return
        if slot in SLEEP_SENSOR_FIELDS:
            if slot == ENUMS["FP2_SLEEP_STATUS_MAGIC"]:
                self.sleep_sensor_pending = {}
            self.sleep_sensor_pending[SLEEP_SENSOR_FIELDS[slot]] = value
            magic = self.sleep_sensor_pending.get("magic")
            end = ENUMS["FP2_SLEEP_STATUS_END"] - 1
            if slot == end:
                count = end - ENUMS["FP2_SLEEP_STATUS_MAGIC"] + 1
                if len(self.sleep_sensor_pending) == count and magic == 0x534C5035:
                    self.sleep_sensor = dict(self.sleep_sensor_pending, t=stamp)
                    import struct

                    for field in (
                        "obs_raw_peak_power",
                        "obs_raw_ref_power",
                        "obs_raw_ref_i",
                        "obs_raw_ref_q",
                        "obs_raw_dispersion",
                        "obs_spectrum_peak",
                        "mss_area_energy",
                    ):
                        if field in self.sleep_sensor:
                            bits = self.sleep_sensor[field]
                            self.sleep_sensor[field + "_bits"] = bits
                            value = struct.unpack("<f", struct.pack("<I", bits))[0]
                            self.sleep_sensor[field] = (
                                value if math.isfinite(value) else None
                            )
                    if self.sleep_sensor.get("obs_valid"):
                        phase = self.sleep_sensor["obs_raw_phase_valid"]
                        self.sleep_sensor["obs_raw_ref_bin"] = (phase >> 16) or 19
                        self.sleep_sensor["obs_raw_phase_valid"] = phase & 0xFFFF
                    if not self.sleep_sensor.get("obs_raw_phase_valid"):
                        if "obs_raw_dispersion" in self.sleep_sensor:
                            self.sleep_sensor["obs_raw_dispersion"] = None
                    if self.sleep_sensor.get("obs_valid"):
                        self.sleep_exhausted_frames = max(
                            self.sleep_exhausted_frames,
                            self.sleep_sensor.get("obs_exhausted_frames", 0),
                        )
                    status = self.sleep_sensor["dpm_status"]
                    if status >= 0x80000000:
                        self.sleep_sensor["dpm_status"] = status - 0x100000000
                self.sleep_sensor_pending = {}
        if slot <= 7:
            self.capture[slot] = value
        if 0x10 <= slot < 0x10 + len(CAPTURE_FIELDS):
            self.capture_counters[CAPTURE_FIELDS[slot - 0x10]] = value
        if slot == 0x56:
            if (
                self.counters
                and value < self.counters[-1]["frames"]
                and self.counters[-1]["frames"] - value < 0x80000000
            ):
                self.restarts.append(
                    dict(
                        t=stamp,
                        source="mss_processed_frames",
                        before=self.counters[-1]["frames"],
                        after=value,
                    )
                )
                self.sleep_word_stream.pending.clear()
            self.counters.append(dict(t=stamp, frames=value))
        if not 0x60 <= slot < 0x60 + len(SLOTS):
            return
        index = slot - 0x60
        if index == 0:
            self.pending = {}
        self.pending[index] = value
        if index != len(SLOTS) - 1:
            return
        if len(self.pending) != len(SLOTS) or self.pending[0] & 1:
            self.pending = {}
            return
        app = next(
            (name for name, magic in MAGICS.items() if magic == self.pending[1]), None
        )
        if app is None:
            raise BenchError(f"unknown timing magic 0x{self.pending[1]:08x}", 5)
        if self.app is not None and app != self.app:
            raise BenchError(f"expected {self.app} timing, received {app}", 5)
        sample = dict(zip(SCHEMAS[app], (self.pending[i] for i in range(len(SLOTS)))))
        if app != "normal":
            sample["application"] = app
        self.latest_snapshot = dict(sample, t=stamp)
        key = sample["sequence"], sample["frame"]
        if key != self.last:
            sample["t"] = stamp
            self.samples.append(sample)
            self.last = key
        self.pending = {}


def frame_rate(samples, expected, tolerance, *, startup=False):
    samples = list(samples)
    if len(samples) < 2 or samples[-1]["t"] - samples[0]["t"] < 0.5:
        raise BenchError(
            "not enough distinct processed-frame observations to verify frame rate", 5
        )
    differences = [
        ((b["frames"] - a["frames"]) & 0xFFFFFFFF) for a, b in zip(samples, samples[1:])
    ]
    if any(value > 0x80000000 for value in differences):
        raise BenchError("processed-frame counter restarted during rate measurement", 5)
    intervals = [b["t"] - a["t"] for a, b in zip(samples, samples[1:])]
    if any(dt <= 0 for dt in intervals):
        raise BenchError("frame-rate observations must have increasing timestamps", 5)
    first, ready = 0, not startup
    if startup:
        # Status transport latency moves frame boundaries between adjacent
        # replies. Establish progress over at least two intervals as a window,
        # using a lower bound: a fast counter is running, even if its final
        # rate fails the separate upper-bound check below. Keep the earliest
        # qualifying start and every later sample, including later stalls.
        for start in range(len(differences) - 1):
            advance = differences[start]
            for end in range(start + 1, len(differences)):
                advance += differences[end]
                dt = samples[end + 1]["t"] - samples[start]["t"]
                if (
                    all(x > 0 for x in differences[start : end + 1])
                    and advance >= expected * dt * (1 - tolerance) - 1
                ):
                    first, ready = start, True
                    break
            if ready:
                break
    observed = samples[first:]
    dt = observed[-1]["t"] - observed[0]["t"]
    differences = differences[first:]
    delta = sum(differences)
    fps = delta / dt if ready else None
    # One frame of integer quantization allowance, in addition to the stated tolerance.
    passed = (
        ready
        and delta > 0
        and abs(delta - expected * dt) <= expected * dt * tolerance + 1
    )
    return dict(
        observed_fps=fps,
        expected_fps=expected,
        tolerance=tolerance,
        seconds=dt,
        advancing_frames=delta,
        passed=passed,
        observations=len(observed),
        startup_ready=ready,
        discarded_startup_observations=first,
        startup_seconds=samples[first]["t"] - samples[0]["t"],
    )


def timing_report(decoder, *, adc=False, app="normal"):
    if app != "normal":
        return mode_timing_report(decoder, app, adc=adc)
    if any(row.get("application", "normal") != "normal" for row in decoder.samples):
        raise BenchError("timing snapshots do not match selected normal application", 5)
    samples = decoder.samples
    if len(samples) < 3:
        raise BenchError(
            "fewer than three complete schema-1 timing snapshots; check relay/Noise logs/build",
            5,
        )
    rows = {}
    for index in CYCLE_SLOTS:
        name = SLOTS[index]
        if 10 <= index <= 14 and not adc:
            continue
        values = sorted(sample[name] for sample in samples)
        rows[name] = dict(
            min_cycles=values[0],
            median_cycles=statistics.median(values),
            p95_cycles=values[math.ceil(0.95 * len(values)) - 1],
            max_cycles=values[-1],
            max_ms=values[-1] / 600000,
            inclusive=name in PARENTS,
            lifetime_max=10 <= index <= 14,
        )
    return dict(
        clock_hz=600000000,
        budget_cycles=49632000,
        samples=len(samples),
        nominal_snapshot_ms=REPORT_MS,
        grouping_frame_residues=sorted({s["frame"] % 10 for s in samples}),
        stages=rows,
        points=[
            dict(
                frame=s["frame"],
                dynamic=s["dynamic_points"],
                static=s["static_points"],
                extra=s["extra_points"],
                fine_attempts=s["fine_attempts"],
                extra_attempts=s["extra_attempts"],
            )
            for s in samples
        ],
        budget_passed=all(s["total"] <= 49632000 for s in samples),
        caps_passed=all(
            s["extra_attempts"] <= 4 and s["extra_points"] <= 1 for s in samples
        ),
        faults=[s["fault"] for s in samples if s["fault"]],
        acquisition=[
            dict(
                frame=s["frame"],
                frame_starts=s["frame_starts"],
                chirps=s["chirps"],
                skipped=s["skipped"],
            )
            for s in samples
        ],
        note="Instrumented, one snapshot/second; inclusive parents overlap children. Not an all-frame maximum or product timing.",
    )


def mode_timing_report(decoder, app, *, adc=False):
    if app == "sleep" and adc:
        raise BenchError("sleep HWA acquisition is not measured by DSS ADC timers", 2)
    samples = list(decoder.samples)
    if len(samples) < 3:
        raise BenchError("fewer than three complete mode timing snapshots", 5)
    if any(row.get("application", "normal") != app for row in samples):
        raise BenchError("timing snapshots do not match selected application", 5)
    indices = (
        [3, *range(15, 24), 28, 35]
        if app == "fall"
        else [3, *range(10, 24), 25, 26, 27]
    )
    if adc:
        indices.extend(range(10, 15))
    indices.append(38)
    stages = {}
    for i in indices:
        name = SCHEMAS[app][i]
        values = sorted(row[name] for row in samples)
        stages[name] = dict(
            min_cycles=values[0],
            median_cycles=statistics.median(values),
            p95_cycles=values[math.ceil(0.95 * len(values)) - 1],
            max_cycles=values[-1],
            max_ms=values[-1] / 600000,
            inclusive=name in ("total", "points", "longest"),
            lifetime_max=10 <= i <= 14 and app == "fall" or i in (25, 26, 27, 38),
        )
    last = samples[-1]
    budget = BUDGETS[app]
    return dict(
        application=app,
        clock_hz=600000000,
        budget_cycles=budget,
        samples=len(samples),
        nominal_snapshot_ms=REPORT_MS,
        grouping_frame_residues=sorted({r["frame"] % 10 for r in samples}),
        stages=stages,
        points=[
            dict(
                frame=r["frame"], dynamic=r["dynamic_points"], static=r["static_points"]
            )
            for r in samples
        ],
        budget_passed=all(
            r["total"] <= budget
            and r["longest"] <= budget
            and r["budget"] == budget
            and not r["overruns"]
            for r in samples
        ),
        caps_passed=all(
            not r["budget_exhausted"] and not r.get("exhausted_frames", 0)
            for r in samples
        )
        and not (app == "sleep" and decoder.sleep_exhausted_frames),
        sleep_observation=decoder.sleep_sensor if app == "sleep" else None,
        margin_passed=all(r["longest"] <= 0.75 * budget for r in samples),
        cache_passed=all(r["cache"] == (3 if app == "fall" else 1) for r in samples),
        acquisition_passed=all(not r["skipped"] for r in samples),
        faults=[r["fault"] for r in samples if r["fault"]],
        lifetime=dict(
            longest_cycles=last["longest"],
            longest_ms=last["longest"] / 600000,
            longest_frame=last["longest_frame"],
            deadline_overruns=last["overruns"],
            exhausted_frames=decoder.sleep_exhausted_frames
            if app == "sleep"
            else last.get("exhausted_frames"),
            cloud_max_cycles=last.get("cloud_max") if app == "sleep" else None,
            fine_max_cycles=last.get("fine_max") if app == "sleep" else None,
            vital_max_cycles=last.get("vital_max") if app == "sleep" else None,
        ),
        acquisition=[
            dict(frame=r["frame"], frame_starts=r["frame_starts"], skipped=r["skipped"])
            for r in samples
        ],
        note="Lifetime maxima cover frames between reports; stage timers are sampled/inclusive. Sleep DSS timers do not certify its 40 us MSS HWA deadline or physical vital rates.",
    )


def mode_observations(decoder, app):
    # Absence of a reported scalar is unknown, never a zero physiological rate.
    fields = {
        "fall": {
            "alarm": ATTRIBUTES["FP2_ATTR_FALL_EVENT"],
            "presence": ATTRIBUTES["FP2_ATTR_ROOM_PRESENCE"],
        },
        "sleep": {
            "state": ATTRIBUTES["FP2_ATTR_SLEEP_STATE"],
            "bed_presence": ATTRIBUTES["FP2_ATTR_SLEEP_PRESENCE"],
            "in_out": ATTRIBUTES["FP2_ATTR_BED_IN_OUT"],
            "sleep_event": ATTRIBUTES["FP2_ATTR_SLEEP_EVENT"],
        },
    }.get(app, {})
    return dict(
        application=app,
        latest={
            name: decoder.mode_reports.get(attribute)
            for name, attribute in fields.items()
        },
        sensor=decoder.sleep_sensor,
        path=decoder.sleep_path,
        vitals=decoder.vitals,
        target_reports=list(decoder.target_reports),
        target_report_gaps=decoder.target_report_gaps,
        incomplete_target_report=decoder.target_pending is not None,
        reset_reports=decoder.reset_reports,
        raw_scalars={
            f"{attribute:04x}": row for attribute, row in decoder.mode_reports.items()
        },
        note="Raw reported values/types, no physiological validation or startup sleep-stage claim; missing is unknown. All target, state and reset reports remain in the event log.",
    )


def print_timing(report, stream):
    print(
        "Stage (inclusive parents overlap)       median cycles    max cycles    max ms",
        file=stream,
    )
    for name, row in report["stages"].items():
        print(
            f"{name:38} {row['median_cycles']:13,.0f} {row['max_cycles']:13,} {row['max_ms']:9.3f}",
            file=stream,
        )
    print(
        f"Frame budget: {report['budget_cycles']:,} cycles / {report['budget_cycles'] / 600000:.3f} ms; {report['samples']} sampled frames; "
        f"modulo-ten phases {report['grouping_frame_residues']}",
        file=stream,
    )
    totals = [p["dynamic"] + p["static"] for p in report["points"]]
    print(
        f"Points/frame (sampled): min {min(totals)}, median {statistics.median(totals):g}, max {max(totals)}",
        file=stream,
    )
    if report.get("lifetime"):
        life = report["lifetime"]
        print(
            f"Lifetime longest: frame {life['longest_frame']}, {life['longest_cycles']:,} cycles / {life['longest_ms']:.3f} ms",
            file=stream,
        )


def main(argv=None):
    import argparse
    import json
    import sys

    parser = argparse.ArgumentParser(
        description="Decode saved bench events offline; never contacts a device."
    )
    parser.add_argument("log", type=Path)
    parser.add_argument("--app", choices=list(SCHEMAS), default="normal")
    parser.add_argument(
        "--vitals",
        action="store_true",
        help="sleep UART packets and validity, without timing requirements",
    )
    parser.add_argument(
        "--csv", type=Path, help="write timestamped sleep packets; requires --vitals"
    )
    parser.add_argument("--adc", action="store_true")
    args = parser.parse_args(argv)
    decoder = Decoder(args.app)
    result = dict(version=1, ok=False)
    try:
        with args.log.open() as stream:
            for line in stream:
                if line.strip():
                    decoder.ingest(json.loads(line))
        if args.csv and not args.vitals:
            raise BenchError("--csv requires --vitals", 2)
        if args.vitals:
            if args.app != "sleep":
                raise BenchError("--vitals requires --app sleep", 2)
            rows = list(decoder.vital_packets)
            result.update(
                ok=bool(rows),
                mode=mode_observations(decoder, "sleep"),
                packets=rows,
                packet_total=decoder.vital_packets_total,
                omitted_packets=decoder.vital_packets_total - len(rows),
                note="UTC is host receive time. Reported rates require ESP32 validity; packet freshness is not a DSP estimate clock. Full events preserve silence/disconnects.",
            )
            if args.csv:
                import csv

                with args.csv.open("x", newline="") as stream:
                    fields = list(rows[0]) if rows else ["utc", "t"]
                    writer = csv.DictWriter(stream, fieldnames=fields)
                    writer.writeheader()
                    writer.writerows(rows)
        else:
            report = timing_report(decoder, adc=args.adc, app=args.app)
            print_timing(report, sys.stderr)
            result.update(
                ok=report["budget_passed"]
                and report["caps_passed"]
                and not report["faults"]
                and report.get("margin_passed", True)
                and report.get("cache_passed", True)
                and report.get("acquisition_passed", True),
                timing=report,
            )
    except (ValueError, OSError) as error:
        result["error"] = str(error)
    result["latest_dss_status"] = decoder.latest_snapshot
    result["sleep_sensor"] = decoder.sleep_sensor
    print(json.dumps(result, indent=2))
    return 0 if result["ok"] else 5


if __name__ == "__main__":
    raise SystemExit(main())
