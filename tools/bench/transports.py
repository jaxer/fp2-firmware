"""Bounded ESPHome and flashrom edges. Imported only for explicit live commands."""

import asyncio
import base64
import inspect
import importlib.metadata
import math
import os
from pathlib import Path
import re
import secrets
import signal
import time
from .profile import BenchError, FLASH_BYTES


def load_key(profile):
    # The owner's key file holds a scalar; never print/copy the file or its value.
    pattern = re.compile(
        r"^\s*"
        + re.escape(profile.key_name)
        + r"""\s*:\s*(["']?)([^"'\s#]+)\1\s*(?:#.*)?$"""
    )
    values = [
        m[2]
        for line in profile.secrets_file.read_text().splitlines()
        if (m := pattern.match(line))
    ]
    try:
        valid = (
            len(values) == 1 and len(base64.b64decode(values[0], validate=True)) == 32
        )
    except ValueError:
        valid = False
    if not valid:
        raise BenchError(
            "secrets file must contain one valid scalar ESPHome Noise key (value withheld)",
            2,
        )
    return values[0]


class Process:
    """No shell/pipelines; preserve actual exit status, kill timed-out process groups."""

    def __init__(self, directory):
        self.directory = Path(directory)
        self.number = 0

    async def __call__(self, argv, timeout, *, cwd=None):
        self.number += 1
        log = self.directory / f"command-{self.number:03d}.log"
        self.directory.mkdir(parents=True, exist_ok=True, mode=0o700)
        with open(log, "wb", opener=lambda p, f: os.open(p, f, 0o600)) as stream:
            process = await asyncio.create_subprocess_exec(
                *map(str, argv),
                cwd=cwd,
                stdout=stream,
                stderr=asyncio.subprocess.STDOUT,
                start_new_session=True,
                umask=0o077,
            )
            try:
                await asyncio.wait_for(process.wait(), timeout)
            except BaseException as error:
                try:
                    os.killpg(process.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                try:
                    await asyncio.wait_for(process.wait(), 5)
                except asyncio.TimeoutError:
                    try:
                        os.killpg(process.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    try:
                        await asyncio.wait_for(process.wait(), 5)
                    except asyncio.TimeoutError:
                        raise BenchError(
                            f"process group {process.pid} did not terminate; inspect {log}",
                            4,
                        ) from None
                if isinstance(error, asyncio.TimeoutError):
                    raise BenchError(
                        f"{Path(str(argv[0])).name} exceeded {timeout:g}s; process group terminated; see {log}",
                        4,
                    ) from None
                raise
        if process.returncode:
            error = BenchError(
                f"{Path(str(argv[0])).name} exited {process.returncode}; see {log}"
            )
            error.log = log
            raise error
        return log


class Flashrom:
    def __init__(self, profile, process):
        self.profile, self.process = profile, process

    def preflight(self):
        import shutil

        if shutil.which(self.profile.flashrom) is None:
            raise BenchError(
                "flashrom executable unavailable; recovery requires the configured programmer",
                2,
            )
        if not Path(self.profile.serial).exists():
            raise BenchError(
                "configured serprog serial path is absent; recovery is unavailable", 2
            )

    async def command(self, *args):
        p = self.profile
        programmer = f"serprog:dev={p.serial},spispeed={p.spispeed}"
        return await self.process(
            [p.flashrom, "-p", programmer, "-c", p.flash_chip, *args],
            p.programmer_timeout,
        )

    async def write_verified(self, image):
        await self.command("-w", image)
        await self.verify(image)

    async def verify(self, image):
        await self.command("-v", image)

    async def read(self, image):
        image = Path(image)
        if image.exists():
            raise BenchError("refusing to overwrite flash readback " + str(image), 5)
        await self.command("-r", image)
        if image.stat().st_size != FLASH_BYTES:
            raise BenchError("programmer readback is not 8 MiB")
        image.chmod(0o600)

    async def read_releases(self, image):
        """Only journal+banks; reduce the reset-held post-confirmation window."""
        image = Path(image)
        if image.exists():
            raise BenchError("refusing to overwrite release readback " + str(image), 5)
        layout = image.with_suffix(".layout")
        layout.write_text("00540000:007effff releases\n")
        layout.chmod(0o600)
        await self.command("-l", layout, "-i", "releases", "-r", image)
        if image.stat().st_size != FLASH_BYTES:
            raise BenchError("release readback is not an8-MiB sparse image")
        image.chmod(0o600)


class ESPHome:
    def __init__(
        self,
        profile,
        sink=lambda event: None,
        *,
        client_factory=None,
        key_loader=load_key,
        clock=time.monotonic,
    ):
        self.profile, self.sink, self.clock = profile, sink, clock
        self.client_factory, self.key_loader = client_factory, key_loader
        self.client = None
        self.queue = asyncio.Queue(maxsize=16384)
        self.services = {}
        self.entities = {}
        self.latest = {}
        self.key = None
        self.info = None
        self.closing = False
        self.overflow = False
        self.recording_error = False
        self.upload_touched = None
        self.last_health_requests = []

    def emit(self, event):
        event["t"] = self.clock()
        try:
            self.sink(event)
        except OSError:
            # Keep control acknowledgments usable for mandatory restoration.
            self.recording_error = True
        except BenchError as error:
            # Surface decoder failure in the awaiting flow, not a swallowed API callback.
            event = dict(
                kind="telemetry_error",
                t=event["t"],
                message=str(error),
                code=error.code,
            )
        if self.queue.full():
            self.overflow = True
            return
        self.queue.put_nowait(event)

    async def connect(self):
        if self.client:
            return
        if self.client_factory is None:
            try:
                from aioesphomeapi import APIClient
            except ImportError:
                raise BenchError(
                    "install tools/bench/requirements.txt in the Python environment running project.py",
                    2,
                ) from None
            if importlib.metadata.version("aioesphomeapi") != "46.34.0":
                raise BenchError(
                    "bench transport requires pinned aioesphomeapi==46.34.0; install tools/bench/requirements.txt",
                    2,
                )
            factory = APIClient
        else:
            factory = self.client_factory
        self.key = self.key_loader(self.profile)
        self.client = factory(self.profile.host, self.profile.port, noise_psk=self.key)
        try:
            await asyncio.wait_for(
                self.client.connect(on_stop=self.stopped, login=True, log_errors=False),
                self.profile.connect_timeout,
            )
            info = await asyncio.wait_for(
                self.client.device_info(), self.profile.connect_timeout
            )
            self.info = dict(
                name=info.name, mac=info.mac_address, esphome=info.esphome_version
            )
            entities, services = await asyncio.wait_for(
                self.client.list_entities_services(), self.profile.connect_timeout
            )
            self.entities = {
                e.key: dict(
                    name=e.name,
                    object_id=getattr(e, "object_id", ""),
                    type=type(e).__name__,
                )
                for e in entities
            }
            self.services = {entry.name: entry for entry in services}
            self.client.subscribe_states(self.on_state)
            if self.client_factory is None:
                from aioesphomeapi import LogLevel

                level = LogLevel.LOG_LEVEL_INFO
            else:
                level = 3  # INFO for injected edge fixtures, no optional dependency
            self.client.subscribe_logs(self.on_log, log_level=level, dump_config=False)
        except BaseException as error:
            await self.close()
            if isinstance(error, BenchError):
                raise
            if isinstance(error, asyncio.TimeoutError):
                raise BenchError(
                    "ESPHome connection/entity discovery deadline exceeded", 4
                ) from None
            if isinstance(error, Exception):
                raise BenchError(
                    "ESPHome connection/entity discovery failed ("
                    + type(error).__name__
                    + ")"
                ) from None
            raise

    async def stopped(self, expected):
        if not self.closing:
            self.emit(dict(kind="disconnect", expected=bool(expected)))

    def on_state(self, state):
        entity = self.entities.get(
            state.key, dict(name=str(state.key), object_id="", type="unknown")
        )
        value = getattr(state, "state", None)
        if isinstance(value, float) and not math.isfinite(value):
            value = None
        if not isinstance(value, (str, int, float, bool, type(None))):
            value = str(value)
        if isinstance(value, str) and self.key:
            value = value.replace(self.key, "[credential withheld]")
        event = dict(kind="state", **entity, value=value)
        self.latest[state.key] = event
        self.emit(event)

    def on_log(self, message):
        raw = message.message
        text = raw.decode(errors="replace") if isinstance(raw, bytes) else str(raw)
        if self.key:
            text = text.replace(self.key, "[credential withheld]")
        self.emit(dict(kind="log", message=re.sub(r"\x1b\[[0-9;]*m", "", text)))

    async def close(self):
        if self.client:
            client, self.client = self.client, None
            self.closing = True
            try:
                await asyncio.wait_for(client.disconnect(), 5)
            except (Exception, asyncio.CancelledError):
                pass
            self.closing = False
        self.key = None

    def require(self, *names):
        missing = [name for name in names if name not in self.services]
        if missing:
            raise BenchError(
                "ESP32 lacks required action(s): "
                + ", ".join(missing)
                + "; use the recovery profile"
            )

    async def action(self, name, arguments):
        self.require(name)
        try:
            result = self.client.execute_service(self.services[name], arguments)
            if inspect.isawaitable(result):
                await asyncio.wait_for(result, self.profile.action_timeout)
        except asyncio.TimeoutError:
            raise BenchError("ESPHome action timed out: " + name, 4) from None
        except Exception as error:
            raise BenchError(
                f"ESPHome action {name} failed ({type(error).__name__})"
            ) from None

    def drain(self):
        while not self.queue.empty():
            self.queue.get_nowait()

    async def wait(self, predicate, timeout, description):
        deadline = self.clock() + timeout
        while self.clock() < deadline:
            if self.overflow:
                raise BenchError(
                    "ESPHome event queue overflowed; observations are incomplete"
                )
            try:
                event = await asyncio.wait_for(
                    self.queue.get(), max(0.001, deadline - self.clock())
                )
            except asyncio.TimeoutError:
                break
            if event["kind"] == "telemetry_error":
                raise BenchError(event["message"], event["code"])
            if event["kind"] == "disconnect":
                raise BenchError("ESPHome disconnected while " + description)
            if predicate(event):
                return event
        raise BenchError("timeout waiting for " + description, 4)

    async def scene(self, value=None):
        """Explicit retained-mode write/readback, serialized by the bench lease."""
        if value is not None and (type(value) is not int or not 0 <= value <= 9):
            raise BenchError("scene must be an integer in 0..9", 2)
        operation = 4 if value is None else 3

        def reply(event):
            if event["kind"] != "log" or event["t"] < started:
                return False
            if "Radar scene request rejected" in event["message"]:
                raise BenchError("ESP32 rejected scene request", 5)
            match = re.search(
                r"Radar scene reply: operation=(\d+) value=(\d+)", event["message"]
            )
            if not match or int(match[1]) != operation:
                return False
            if value is not None and int(match[2]) != 0:
                raise BenchError("radar rejected retained scene change", 5)
            return True

        # Reads are idempotent; a busy UART can lose a request or its reply.
        # Never retry the persistent setter implicitly.
        for attempt in range(1, 4 if value is None else 2):
            self.drain()
            started = self.clock()
            await self.action(
                "request_radar_scene", dict(scene=-1 if value is None else value)
            )
            try:
                event = await self.wait(
                    reply,
                    self.profile.action_timeout,
                    f"fresh scene readback (attempt {attempt}/3)"
                    if value is None
                    else "scene acknowledgement",
                )
                break
            except BenchError as error:
                if value is not None or error.code != 4 or attempt == 3:
                    raise
                self.emit(
                    dict(
                        kind="scene_retry",
                        attempt=attempt,
                        reason="scene readback timeout",
                    )
                )
        if value is None:
            return int(re.search(r"value=(\d+)", event["message"])[1])
        # The acknowledged setter persists several records and resets after ACK.
        # Observe beyond the firmware's reset delay before asking the new app.
        await self.observe(5)
        actual = await self.scene()
        if actual != value:
            raise BenchError("retained scene readback differs after restart", 5)
        return actual

    async def sleep_desk(self, enabled=None, *, timeout=None):
        self.drain()
        await self.action(
            "configure_sleep_desk",
            dict(enabled=-1 if enabled is None else int(enabled)),
        )

        def reply(event):
            if event["kind"] != "log":
                return False
            if "Sleep desk request rejected" in event["message"]:
                raise BenchError("ESP32 rejected desk override", 5)
            return re.search(
                r"Sleep desk orientation: enabled=([01])", event["message"]
            )

        event = await self.wait(
            reply,
            self.profile.action_timeout if timeout is None else timeout,
            "desk orientation override",
        )
        actual = bool(int(re.search(r"enabled=([01])", event["message"])[1]))
        if enabled is not None and actual != enabled:
            raise BenchError("desk override differs", 5)
        return actual

    async def sleep_setting(self, attribute, *, timeout=None):
        started = self.clock()
        self.drain()
        await self.action("request_sleep_setting", dict(attribute=attribute))

        def reply(event):
            if event["kind"] != "log":
                return False
            if "Sleep setting request rejected" in event["message"]:
                raise BenchError("ESP32 rejected sleep setting", 5)
            match = re.search(
                r"Sleep setting reply: id=([0-9a-fA-F]+) status=(\d+)", event["message"]
            )
            if not match or int(match[1], 16) != attribute:
                return False
            if int(match[2]) != 0:
                raise BenchError("radar rejected seated setting", 5)
            return True

        event = await self.wait(
            reply,
            self.profile.action_timeout if timeout is None else timeout,
            "sleep setting acknowledgement",
        )
        return dict(
            attribute=attribute,
            status=0,
            t=event["t"],
            ack_seconds=event["t"] - started,
        )

    async def hold(self, held):
        self.drain()
        await self.action("hold_radar_reset", dict(hold=held))
        pattern = (
            r"Radar reset held: configured=1 level=0"
            if held
            else r"Radar reset released: level=1 restored=1"
        )
        await self.wait(
            lambda e: e["kind"] == "log" and re.search(pattern, e["message"]),
            self.profile.action_timeout,
            "verified reset " + ("hold" if held else "release"),
        )

    async def reset_context(self):
        # GPIO hold/release does not clear ESP32 recovery_held_/armed_generation.
        # The existing reset action clears them before pulsing the restored radar.
        self.drain()
        await self.action("reset_radar", {})
        deadline = self.clock() + 1
        while self.clock() < deadline:
            try:
                event = await asyncio.wait_for(
                    self.queue.get(), max(0.001, deadline - self.clock())
                )
            except asyncio.TimeoutError:
                return
            if event["kind"] == "telemetry_error":
                raise BenchError(event["message"], event["code"])
            if event["kind"] == "disconnect":
                raise BenchError("ESPHome disconnected during restored radar reset")
            if event["kind"] == "log" and (
                "Radar reset request failed" in event["message"]
                or "Radar reset pulse:" in event["message"]
            ):
                raise BenchError("ESP32 rejected/failed restored radar reset")

    async def probe(self):
        # The ESP32 refuses recovery/reset while an upload is active; its own
        # inactivity deadline is 30 s. Observe that deadline before requesting it.
        if self.upload_touched is not None:
            quiet = 30.5 - (self.clock() - self.upload_touched)
            if quiet > 0:
                await self.observe(quiet)
        self.drain()
        # A non-special ticket requests the existing reset-into-loader ladder.
        ticket = secrets.randbelow(0x7FFFFFFE) + 1
        if ticket == 1000001:
            ticket += 1
        await self.action("open_radar_recovery", dict(ticket=ticket))
        event = await self.wait(
            lambda e: (
                e["kind"] == "state"
                and str(e["value"]).split()[:3] == [str(ticket), "0", "5"]
                and str(e["value"]).split()[-1] in ("ok", "rejected", "timeout")
            ),
            self.profile.action_timeout,
            "loader recovery probe",
        )
        if str(event["value"]).split()[-1] != "ok":
            raise BenchError("loader did not acknowledge the recovery probe", 4)

    async def upload(self, bundle, generation):
        # Reuse the shipped uploader's packet and resume/block boundary rules.
        from tools.device.radar_upload import command_packet, stream_bank
        from tools.release.pack_radar_release import pack_release

        payload = pack_release(Path(bundle).read_bytes(), "a", generation).payload
        self.drain()

        async def send(command, value, block=b""):
            for attempt in range(3):
                ticket = secrets.randbelow(0xFFFFFFFF) + 1
                packet = command_packet(command, generation, value, ticket, block)
                self.upload_touched = self.clock()
                await self.action(
                    "upload_radar_release", dict(payload_hex=packet.hex())
                )
                try:
                    event = await self.wait(
                        lambda e: (
                            e["kind"] == "state"
                            and str(e["value"]).split()[:3]
                            == [str(ticket), str(generation), str(command)]
                            and str(e["value"]).split()[-1]
                            in ("ok", "rejected", "timeout")
                        ),
                        self.profile.action_timeout,
                        f"upload command {command}",
                    )
                except BenchError as error:
                    if error.code == 4:
                        continue
                    raise
                fields = str(event["value"]).split()
                if len(fields) != 5:
                    raise BenchError("malformed upload result")
                if fields[-1] == "ok":
                    return int(fields[3])
                if fields[-1] == "rejected":
                    current = getattr(self, "current_generation", None)
                    detail = (
                        f"; generation {generation} not equal to current+1 ({current}+1={current + 1})"
                        if command == 1
                        and current is not None
                        and generation != current + 1
                        else f"; generation {generation}, last observed journal current={current}; the protocol has no finer rejection code"
                    )
                    raise BenchError(
                        f"upload command {command} rejected at offset {fields[3]}"
                        + detail
                    )
            raise BenchError(
                f"upload command {command} timed out after three attempts", 4
            )

        try:
            await asyncio.wait_for(
                stream_bank(payload, send), self.profile.upload_timeout
            )
        except asyncio.TimeoutError:
            raise BenchError("whole-bank upload deadline exceeded", 4) from None

    async def trial(self, generation, previous):
        self.drain()
        await self.action(
            "start_radar_trial",
            dict(generation=generation, previous_generation=previous),
        )

        def terminal(event):
            if event["kind"] != "log":
                return False
            text = event["message"]
            failures = (
                "Radar trial request rejected",
                "Previous radar release is processing frames",
                "Radar trial timed out, checking rollback",
                "Radar trial preflight failed",
                "Radar rollback could not be verified",
                "Radar reset line did not complete its pulse",
            )
            if any(value in text for value in failures):
                reason = (
                    "candidate produced no confirming health within the ESP32 30-second trial; "
                    "rollback to the previous image completed. "
                    if "Previous radar release" in text
                    else ""
                )
                raise BenchError("trial failed: " + reason + text, 5)
            return "Radar release confirmed" in text

        # Installed RadarTrial rolls back at30s. Do not spend another70s
        # waiting for a lost terminal log; timeout is failure, never approval.
        await self.wait(
            terminal,
            min(35, self.profile.trial_timeout),
            "candidate health and read-back confirmation (ESP32 deadline30s +5s log allowance)",
        )

    async def health_window(self, generation, seconds=5):
        """Poll status after confirmation; never reset, arm or confirm a release."""
        from .reports import HEALTH_LINE

        if generation <= 0:
            raise BenchError(
                "post-confirmation polling requires a nonzero confirmed generation", 5
            )
        # A dropped UART/API reply must not invalidate a full window of actual
        # advancing counters. Retries are STATUS only, never trial/reset/confirm.
        self.last_health_requests = []
        replies = 0
        for index in range(1 if seconds == 0 else 6):
            for attempt in range(1, 4):
                self.drain()
                ticket = secrets.randbelow(0x7FFFFFFE) + 1
                record = dict(
                    index=index, attempt=attempt, t=self.clock(), ticket=ticket
                )
                self.last_health_requests.append(record)
                await self.action(
                    "request_radar_release_status",
                    dict(generation=generation, ticket=ticket),
                )

                def status(event):
                    if event["kind"] != "log":
                        return False
                    if "Radar status request rejected" in event["message"]:
                        raise BenchError(
                            "ESP32 rejected the read-only post-confirmation status request",
                            5,
                        )
                    match = HEALTH_LINE.search(event["message"])
                    if match and int(match[1]) == 1 and int(match[2]) != generation:
                        raise BenchError(
                            f"running generation {match[2]} differs from requested {generation}; "
                            "old/rolled-back image is responding, not a STATUS timeout",
                            5,
                        )
                    return bool(
                        match and int(match[1]) == 1 and int(match[2]) == generation
                    )

                try:
                    event = await self.wait(
                        status,
                        min(3.0, self.profile.action_timeout),
                        "post-confirmation release status",
                    )
                except BenchError as error:
                    if (
                        error.code != 4
                        or str(error)
                        != "timeout waiting for post-confirmation release status"
                    ):
                        raise
                    record.update(status="timeout", seconds=self.clock() - record["t"])
                    continue
                match = HEALTH_LINE.search(event["message"])
                record.update(
                    status="reply",
                    seconds=self.clock() - record["t"],
                    frames=int(match[3]),
                    reply_t=event["t"],
                )
                replies += 1
                break
            if seconds and index < 5:
                await self.observe(seconds / 5)
        if not replies:
            raise BenchError(
                "timeout waiting for post-confirmation release status (three bounded STATUS attempts per sample)",
                4,
            )
        return "request_radar_release_status"

    async def observe(self, seconds, *, reconnect=False):
        started = self.clock()
        deadline = started + seconds
        reconnects = 0
        while self.clock() < deadline:
            if self.recording_error:
                raise BenchError(
                    "observation log could not be persisted; observations are incomplete",
                    2,
                )
            if self.overflow:
                raise BenchError(
                    "ESPHome event queue overflowed; observations are incomplete"
                )
            try:
                event = await asyncio.wait_for(
                    self.queue.get(), min(1, max(0.001, deadline - self.clock()))
                )
            except asyncio.TimeoutError:
                continue
            if event["kind"] == "telemetry_error":
                raise BenchError(event["message"], event["code"])
            if event["kind"] == "disconnect":
                if not reconnect or reconnects == 3:
                    raise BenchError("ESPHome disconnected during observation")
                reconnects += 1
                await self.close()
                await self.connect()
                self.emit(dict(kind="reconnected", attempt=reconnects))
        return dict(
            reconnects=reconnects,
            entities=list(self.latest.values()),
            requested_seconds=seconds,
            elapsed_seconds=self.clock() - started,
            started_at=started,
            ended_at=self.clock(),
        )
