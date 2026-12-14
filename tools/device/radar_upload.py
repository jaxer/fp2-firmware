"""Stage and arm a radar release through an ESPHome recovery profile."""

from pathlib import Path

import argparse
import asyncio
import base64
import binascii
import os
import secrets
import struct
import zlib

from tools.release.pack_radar_release import BANK_SIZE, pack_release

ATTRIBUTE = 0xF251
BEGIN, BLOCK, SEAL, RECOVERY_PROBE = 1, 2, 3, 5
BLOCK_BYTES = 512
SERVICE = "upload_radar_release"
RECOVERY_SERVICE = "open_radar_recovery"
RESULT = "radar_upload_result"


def command_packet(command, generation, value, ticket, block=b""):
    if (command == BLOCK and len(block) != BLOCK_BYTES) or (command != BLOCK and block):
        raise ValueError("invalid upload block size")
    return (
        struct.pack(
            ">HBHBBIII",
            ATTRIBUTE,
            6,
            14 + len(block),
            1,
            command,
            generation,
            value,
            ticket,
        )
        + block
    )


async def stream_bank(payload, send):
    offset = await send(BEGIN, zlib.crc32(payload))
    if not 0 <= offset <= len(payload) or offset % BLOCK_BYTES:
        raise ValueError("radar returned an invalid resume offset")
    for start in range(offset, len(payload), BLOCK_BYTES):
        done = await send(BLOCK, start, payload[start : start + BLOCK_BYTES])
        if done != start + BLOCK_BYTES:
            raise ValueError("radar acknowledged an unexpected block boundary")
    if await send(SEAL, 0) != len(payload):
        raise ValueError("radar did not acknowledge a complete bank")


async def upload(host, port, key, generation, payload, *, recover=False):
    from aioesphomeapi import (
        APIClient,
        APIConnectionError,
        TextSensorInfo,
        TextSensorState,
    )

    client = APIClient(host, port, noise_psk=key)
    try:
        await client.connect(login=True, log_errors=False)
    except APIConnectionError as error:
        raise ValueError(
            f"unable to establish encrypted ESPHome session ({type(error).__name__})"
        ) from None
    try:
        entities, services = await client.list_entities_services()
        service = next((entry for entry in services if entry.name == SERVICE), None)
        result = next(
            (
                entry
                for entry in entities
                if isinstance(entry, TextSensorInfo)
                and (entry.object_id == RESULT or entry.name == "Radar upload result")
            ),
            None,
        )
        if service is None or result is None:
            raise ValueError(
                "device lacks the radar recovery upload action or result sensor"
            )
        loop = asyncio.get_running_loop()
        expected = None
        pending = None

        def on_state(state):
            if not isinstance(state, TextSensorState) or state.key != result.key:
                return
            fields = state.state.split()
            if len(fields) != 5 or fields[4] not in ("ok", "rejected", "timeout"):
                return
            try:
                ticket, release, command, offset = map(int, fields[:4])
            except ValueError:
                return
            if (
                (ticket, release, command) == expected
                and pending is not None
                and not pending.done()
            ):
                pending.set_result((offset, fields[4]))

        client.subscribe_states(on_state)

        if recover:
            rescue = next(
                (entry for entry in services if entry.name == RECOVERY_SERVICE), None
            )
            if rescue is None:
                raise ValueError("device lacks the loader recovery action")
            ticket = secrets.randbelow(0x7FFFFFFF) + 1
            expected = (ticket, 0, RECOVERY_PROBE)
            pending = loop.create_future()
            await client.execute_service(rescue, {"ticket": ticket})
            try:
                _, status = await asyncio.wait_for(pending, timeout=18)
            except TimeoutError:
                raise ValueError(
                    "radar loader did not acknowledge the recovery probe"
                ) from None
            if status != "ok":
                raise ValueError("radar loader did not enter recovery")

        async def send(command, value, block=b""):
            nonlocal expected, pending
            for _ in range(3):
                ticket = secrets.randbelow(0xFFFFFFFF) + 1
                expected = (ticket, generation, command)
                pending = loop.create_future()
                packet = command_packet(command, generation, value, ticket, block)
                await client.execute_service(service, {"payload_hex": packet.hex()})
                try:
                    offset, status = await asyncio.wait_for(pending, timeout=18)
                except TimeoutError:
                    continue
                if status == "ok":
                    return offset
                if status == "rejected":
                    raise ValueError(
                        f"radar rejected command {command} at bank offset {offset:#x}"
                    )
            raise ValueError(f"radar did not acknowledge command {command}")

        await stream_bank(payload, send)
    except APIConnectionError as error:
        raise ValueError(
            f"encrypted ESPHome session failed ({type(error).__name__})"
        ) from None
    finally:
        await client.disconnect()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--application-bundle", type=Path, required=True)
    parser.add_argument("--generation", type=int, required=True)
    parser.add_argument("--host")
    parser.add_argument("--port", type=int, default=6053)
    parser.add_argument(
        "--execute", action="store_true", help="Write and arm the inactive radar bank"
    )
    parser.add_argument(
        "--recover",
        action="store_true",
        help="Request a reset into source loader recovery first",
    )
    args = parser.parse_args(argv)
    try:
        # Application bytes and header are bank-neutral. The running radar
        # validates its boot receipt and chooses the inactive bank.
        release = pack_release(
            args.application_bundle.read_bytes(), "a", args.generation
        )
        if not args.execute:
            print(
                f"Generation {args.generation}: {BANK_SIZE} bytes, CRC32 {zlib.crc32(release.payload):08x}"
            )
            return
        if not args.host:
            raise ValueError("--host is required with --execute")
        key = os.environ.get("FP2_RECOVERY_API_KEY", "")
        try:
            valid_key = len(base64.b64decode(key, validate=True)) == 32
        except binascii.Error:
            valid_key = False
        if not valid_key:
            raise ValueError(
                "FP2_RECOVERY_API_KEY must contain a valid ESPHome Noise key"
            )
        asyncio.run(
            upload(
                args.host,
                args.port,
                key,
                args.generation,
                release.payload,
                recover=args.recover,
            )
        )
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(f"Radar release {args.generation} verified and armed")


if __name__ == "__main__":
    main()
