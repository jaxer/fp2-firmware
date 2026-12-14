"""Vendor updater transaction; no standalone hardware entrypoint."""

import time
from tools.device.uart_frames import scan
from tools.device.bridge_uart import write_uart, poll_uart
from tools.device import ram_bridge as bridge
from tools.device import radar_xmodem

FLAG = bytes.fromhex("5500011b0200048901270401688e")
# The factory updater resumes application UART traffic about 160 ms after EOT.
POST_TRANSFER_SECONDS = 2


def frames(raw):
    return scan(raw, [(0, len(raw), 0.0, 1)])["frames"] if raw else []


def update_exchange(lines, bundle, event=lambda **row: None):
    lines.received_limit = 262144
    write_uart(lines, FLAG)
    received = bytearray()
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        received.extend(poll_uart(lines))
        if any(
            f["operation"] == 3
            and f["attribute"] == "0x0127"
            and received[f["offset"] + 8 : f["end_offset"] - 2] == b"\x01\x27\0\0"
            for f in frames(received)
        ):
            break
    else:
        raise TimeoutError(
            "no successful0127 ACK; update flag may already be persistent"
        )
    lines.sent.extend(b"B")
    if lines.serial.write(b"B") != 1:
        raise OSError("uncertain radar reset request")
    boot = bridge.parse_boot(lines.read(seconds=8))
    if boot["uart_error_flags_observed"]:
        raise ValueError("UART errors after update reset")
    initial = bytes.fromhex(boot["raw_bytes_hex"])
    events = []
    after_eot = bytearray()
    finishing = False

    class Link:
        def __init__(self):
            self.initial = initial
            self.started = False

        def read(self):
            raw = self.initial if self.initial else poll_uart(lines)
            self.initial = b""
            if not self.started and frames(raw):
                raise RuntimeError(
                    "normal radar frames after reset; updater entry not established"
                )
            return raw

        def write(self, data):
            self.started = True
            write_uart(lines, data)

    def record(**row):
        nonlocal finishing
        if row["kind"] == "eot":
            finishing = True
        elif finishing and row["kind"] == "rx":
            after_eot.extend(bytes.fromhex(row["hex"]))
        events.append(row)
        event(**row)

    result = radar_xmodem.send(Link(), bundle, event=record)
    deadline = time.monotonic() + POST_TRANSFER_SECONDS
    while time.monotonic() < deadline:
        after_eot.extend(poll_uart(lines))
    application_reports = [
        frame
        for frame in frames(after_eot)
        if frame["operation"] == 5 and frame["attribute"] in ("0x0102", "0x0116")
    ]
    return {
        "mode": "PERSISTENT_RADAR_UPDATE",
        "radar_flash_write_requested": True,
        "flag_ack_capture_hex": received.hex(),
        "boot_capture": boot,
        "transport": result,
        "post_transfer_uart_hex": after_eot.hex(),
        "post_transfer_application_reports": application_reports,
        "events": events,
        "image_verified": False,
        "recovery_proven": False,
    }
