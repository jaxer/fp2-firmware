"""Offline artifact steps, using the driver and existing package/capture producers."""

import json
from pathlib import Path
import re
import shlex
import sys
from tools.build.images import (
    elf_to_rprc,
    pack_mstr,
    captured_bss,
    MSS,
    BSS,
    DSS,
    inspect,
    SUPPORTED_BUNDLE_SHA256,
    PUBLIC_VENDOR_BUNDLE_SHA256,
)
from tools.release.radar_layout import PACKAGE_OFFSETS
from tools.release.stage_radar_application import replace_applications
from tools.release.pack_radar_release import pack_release
from .profile import BenchError, ROOT, digest


class Artifacts:
    def __init__(self, profile, process):
        self.profile, self.process = profile, process

    async def command(self, *args):
        return await self.process(
            [sys.executable, *args], self.profile.build_timeout, cwd=ROOT
        )

    async def prepare_sleep_replay(self, output):
        from .preflight import replay_inputs

        replay_inputs()
        from .sleep_replay import build

        output = Path(output)
        output.mkdir(parents=True, exist_ok=True)
        import subprocess

        try:
            self.sleep_library = build(output, timeout=self.profile.build_timeout)
        except subprocess.TimeoutExpired:
            raise BenchError(
                f"native sleep replay compiler exceeded{self.profile.build_timeout:g}seconds; no device accessed",
                2,
            ) from None

    async def replay_sleep(self, log, *, since):
        from .sleep_replay import replay

        records = []
        with Path(log).open() as stream:
            for line in stream:
                event = json.loads(line)
                if event.get("kind") == "sleep_detail" and event.get("t", -1) >= since:
                    try:
                        records.append(replay(self.sleep_library, event["detail"]))
                    except (ValueError, KeyError) as error:
                        records.append(
                            dict(
                                frame=event.get("detail", {}).get("frame"),
                                error=str(error),
                            )
                        )
        return dict(
            records=records,
            passed=bool(records)
            and all(r.get("replay_passed", False) for r in records),
            scope="recorded range slices only",
        )

    async def sleep_sources_preflight(self):
        """Reject unsafe diagnostic IO before the expensive TI compilation."""
        import shutil
        from tools.build.build import prefix

        if not shutil.which(prefix("arm") + "gcc"):
            raise BenchError(
                "ARM compiler required for the sleep diagnostic MMIO preflight; run project.py toolchains",
                2,
            )
        await self.process(
            [
                sys.executable,
                "-m",
                "unittest",
                "tests.bench.test_sleep_stream.SleepWordStreamTests.test_arm_uart_sender_uses_the_real_dss_alias_and_survives_log_loss",
            ],
            min(30, self.profile.build_timeout),
            cwd=ROOT,
        )

    def verify_installed(self, bundle, flash, generation):
        """Bind confirmation to read-back bytes, not an ESP32 cached label.

        STATUS has no hash field. Read the actual confirmed bank through the
        programmer; compare its entire serialized three-application payload.
        The retained OTA bundle also contains bytes never installed in a bank,
        so report its SHA separately from the verified release-bank SHA.
        """
        import hashlib
        import struct
        from .profile import generation_state
        from tools.release.pack_radar_release import BANKS, BANK_SIZE, JOURNAL

        raw = Path(flash).read_bytes()
        state = generation_state(raw)
        if state["confirmed"] != generation:
            raise BenchError(
                f"installed release readback: confirmed generation {state['confirmed']}, "
                f"expected {generation}; collection refused",
                5,
            )
        bank = struct.unpack_from("<I", raw, JOURNAL + 32 * (generation - 1))[0]
        if bank not in (0, 1):
            raise BenchError("installed release has invalid bank selector", 5)
        name = ("a", "b")[bank]
        address = BANKS[name]
        expected = pack_release(Path(bundle).read_bytes(), name, generation).payload
        actual = raw[address : address + BANK_SIZE]
        wanted = hashlib.sha256(expected).hexdigest()
        seen = hashlib.sha256(actual).hexdigest()
        if actual != expected:
            raise BenchError(
                f"installed release-bank SHA-256 mismatch: expected {wanted}, read {seen}; collection refused",
                5,
            )
        return dict(
            generation=generation,
            bank=name,
            bundle_sha256=digest(bundle),
            bank_sha256=seen,
            byte_verified=True,
            readback=str(flash),
        )

    async def build(
        self,
        output,
        *,
        app="normal",
        timing=False,
        adc=False,
        capture=False,
        empty_room_check=False,
        vital_history=False,
        paired_vitals=False,
    ):
        if app not in ("normal", "fall", "sleep"):
            raise BenchError("unknown application " + str(app), 2)
        if app == "sleep" and adc:
            raise BenchError("sleep HWA acquisition does not use DSS ADC timers", 2)
        if paired_vitals and (
            not timing or app != "sleep" or empty_room_check or vital_history
        ):
            raise BenchError(
                "paired vitals require a separate seated sleep timing build", 2
            )
        if vital_history and (not timing or app != "sleep" or empty_room_check):
            raise BenchError("vital history requires seated sleep timing", 2)
        if empty_room_check and (not timing or app != "sleep"):
            raise BenchError("empty-room IQ probe requires sleep timing", 2)
        if capture and app != "normal":
            raise BenchError("capture supports normal only", 2)
        output = Path(output).resolve()
        if not output.is_relative_to(ROOT / ".tools"):
            raise BenchError("bench build output must be in this worktree .tools/", 2)
        dss, arm = output / "dss", output / "mss"
        options = []
        flags = []
        if timing:
            if app == "normal":
                options = ["--layout", "radar/platform/iwr6843/dss/dss_bench_ti.cmd"]
            flags = ["-DFP2_RADAR_BENCH"] + (["-DFP2_RADAR_BENCH_ADC"] if adc else [])
            if paired_vitals:
                flags.append("-DFP2_SLEEP_BENCH_PAIR")
            if empty_room_check:
                flags.append("-DFP2_SLEEP_EMPTY_ROOM_CHECK")
        elif capture:
            options = ["--layout", "radar/platform/iwr6843/dss/dss_capture_ti.cmd"]
            flags = ["-DFP2_RADAR_CAPTURE"]
        try:
            await self.command(
                "project.py",
                "build",
                "dss",
                "--app",
                app,
                "--output",
                dss,
                *options,
                "--",
                *flags,
            )
        except BenchError as error:
            if timing or capture:
                details = ""
                if hasattr(error, "log"):
                    text = error.log.read_text(errors="replace")
                    if "will not fit into available memory" in text:
                        details = " L2/L3 placement overflow; inspect the failed dss.map. All instructions must remain in L2."
                raise BenchError(
                    f"{'timing' if timing else 'capture'} TI build failed; no device changed.{details} {error}"
                ) from None
            raise
        memory = self.memory(dss / "dss.map")
        mss_flags = []
        if timing:
            addresses = set(
                re.findall(
                    r"^\s*([0-9a-fA-F]{8})\s+fp2_dss_bench\s*$",
                    (dss / "dss.map").read_text(),
                    re.M,
                )
            )
            if len(addresses) != 1:
                raise BenchError(
                    "cannot find unique fp2_dss_bench address in linked map", 5
                )
            address = int(addresses.pop(), 16)
            if not 0x7E0000 <= address < 0x81F000:
                raise BenchError("timing block must reside in DSS L2", 5)
            from tools.build.build import DEFAULTS

            defaults = [
                flag.format(gtrack=".tools/radar-gtrack")
                for flag in DEFAULTS["mss/" + app]["cflags"]
            ]
            history = ["-DFP2_SLEEP_BENCH_VITALS"] if vital_history else []
            if paired_vitals:
                history.append("-DFP2_SLEEP_BENCH_PAIR")
            mss_flags = [
                "--cflags="
                + shlex.join(
                    [
                        *defaults,
                        "-DFP2_RADAR_BENCH",
                        f"-DFP2_RADAR_BENCH_DSS=0x{address:x}u",
                        *history,
                    ]
                )
            ]
        elif capture:
            mss_flags = ["--cflags=-O2 -DFP2_RADAR_CAPTURE"]
        await self.command(
            "project.py", "build", "mss", "--app", app, "--output", arm, *mss_flags
        )
        return dict(
            mss=arm / "mss.elf",
            dss=dss / "dss.out",
            memory=memory,
            paired_vitals=paired_vitals,
        )

    @staticmethod
    def memory(path):
        text = Path(path).read_text()
        result = {}
        for name in ("L2", "L3", "HSRAM"):
            match = re.search(
                r"^\s*"
                + name
                + r"\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)",
                text,
                re.M,
            )
            if not match:
                raise BenchError("missing memory summary " + name, 5)
            origin, length, used, free = (int(value, 16) for value in match.groups())
            if used + free != length:
                raise BenchError("invalid linked memory summary " + name, 5)
            result[name] = dict(origin=origin, size=length, used=used, unused=free)
        return result

    async def release_bundle(self, cores, output, app="normal"):
        from .preflight import vendor_bundle_bytes

        original = vendor_bundle_bytes(self.profile)
        output = Path(output)
        output.parent.mkdir(parents=True, exist_ok=True, mode=0o700)

        def packed(pair, radio):
            return pack_mstr(
                [
                    (MSS, elf_to_rprc(pair["mss"].read_bytes(), MSS)),
                    (BSS, radio),
                    (DSS, elf_to_rprc(pair["dss"].read_bytes(), DSS)),
                ]
            )

        if self.profile.application_bundle is not None:
            offset = dict(
                normal=PACKAGE_OFFSETS[1],
                fall=PACKAGE_OFFSETS[3],
                sleep=PACKAGE_OFFSETS[4],
            )[app]
            args = [None, None, None]
            args[["normal", "fall", "sleep"].index(app)] = packed(
                cores, captured_bss(original, offset)
            )
        else:
            # A flash backup of the normal app alone cannot fill the compact fall/sleep slots.
            # Build those cores explicitly; never rely on another run's old ELFs.
            if inspect(original)["sha256"] not in (
                SUPPORTED_BUNDLE_SHA256,
                PUBLIC_VENDOR_BUNDLE_SHA256,
            ):
                raise BenchError(
                    "unsupported vendor bundle; use the verified private input", 5
                )
            radio = captured_bss(original, PACKAGE_OFFSETS[1])
            if radio != captured_bss(self.profile.known_good_bytes(), 0x2D2000):
                raise BenchError(
                    "BSS differs between the vendor bundle and this device backup", 5
                )
            args = []
            for mode in ("normal", "fall", "sleep"):
                pair = (
                    cores
                    if mode == app
                    else await self.build(
                        output.parent / ("retained-" + mode), app=mode
                    )
                )
                args.append(packed(pair, radio))
        bundle = replace_applications(original, *args)
        pack_release(bundle, "a", 1)
        output.write_bytes(bundle)
        output.chmod(0o600)
        return output

    async def capture(self, output):
        output = Path(output)
        cores = await self.build(output / "build", capture=True)
        await self.command(
            "project.py", "build", "loader", "--output", output / "loader"
        )
        known = self.profile.known_good_bytes()
        radio = captured_bss(known, 0x2D2000)
        package = pack_mstr(
            [
                (MSS, elf_to_rprc(cores["mss"].read_bytes(), MSS)),
                (BSS, radio),
                (DSS, elf_to_rprc(cores["dss"].read_bytes(), DSS)),
            ]
        )
        app = output / "normal.mstr"
        app.write_bytes(package)
        image = output / "capture.bin"
        await self.command(
            "-m",
            "tools.bench.radar_capture_prepare",
            self.profile.known_good,
            "--stage",
            output / "loader/stage.mstr",
            "--application",
            app,
            "--output",
            image,
        )
        return image, cores["memory"]

    async def preflight(self, *, bundle=False):
        from .preflight import build_inputs

        await build_inputs(self, bundle=bundle)

    async def replay_preflight(self):
        from .preflight import replay_inputs

        replay_inputs()

    async def extract(self, image, output, *, allow_incomplete=False):
        args = ["-m", "tools.bench.radar_capture_extract", image, "--output", output]
        if allow_incomplete:
            args.append("--allow-incomplete")
        await self.command(*args)
        manifests = list(Path(output).glob("*/manifest.json"))
        if not manifests:
            raise BenchError("no complete capture recordings extracted", 5)
        return [str(path.parent) for path in sorted(manifests)]
