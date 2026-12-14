"""Frame scanning for the radar UART: checksummed normal frames and XMODEM blocks."""

import binascii
import bisect
import hashlib
from collections import Counter


def modbus_crc(data: bytes) -> int:
    crc = 0xFFFF
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def locate(spans: list, offset: int) -> dict:
    # Timestamp precision is that of the recorded read chunk, not each byte.
    index = bisect.bisect_right(spans, (offset, float("inf"))) - 1
    _, _, timestamp, line = spans[index]
    return {"offset": offset, "timestamp": timestamp, "source_line": line}


def scan(stream: bytes, spans: list) -> dict:
    frames, blocks, consumed = [], [], []
    failures = Counter()
    pos = 0
    while pos < len(stream):
        if stream[pos : pos + 3] == b"\x55\x00\x01":
            if pos + 8 > len(stream):
                failures["truncated_normal_header"] += 1
            else:
                length = int.from_bytes(stream[pos + 5 : pos + 7], "big")
                end = pos + 10 + length
                expected = ~(sum(stream[pos : pos + 7]) - 1) & 0xFF
                if stream[pos + 7] != expected:
                    failures["normal_header_checksum"] += 1
                elif end > len(stream):
                    failures["truncated_normal_frame"] += 1
                elif modbus_crc(stream[pos : end - 2]) != int.from_bytes(
                    stream[end - 2 : end], "little"
                ):
                    failures["normal_crc"] += 1
                else:
                    payload = stream[pos + 8 : end - 2]
                    attribute = (
                        int.from_bytes(payload[:2], "big")
                        if len(payload) >= 2
                        else None
                    )
                    frame = {
                        **locate(spans, pos),
                        "end_offset": end,
                        "sequence": stream[pos + 3],
                        "operation": stream[pos + 4],
                        "payload_length": length,
                        "attribute": f"0x{attribute:04x}"
                        if attribute is not None
                        else None,
                        "data_type": payload[2] if len(payload) >= 3 else None,
                    }
                    if attribute == 0x0127:
                        frame["boolean_true"] = payload[2:] == b"\x04\x01"
                    if attribute == 0x0102 and len(payload) == 4 and payload[2] == 0:
                        frame["radar_version"] = payload[3]
                    if attribute == 0x0102 and len(payload) == 5 and payload[2] == 2:
                        frame["radar_version"] = int.from_bytes(payload[3:5], "big")
                    frames.append(frame)
                    consumed.append((pos, end))
                    pos = end
                    continue
        if (
            stream[pos] in (1, 2)
            and pos + 3 <= len(stream)
            and stream[pos + 1] ^ stream[pos + 2] == 0xFF
        ):
            length = 128 if stream[pos] == 1 else 1024
            end = pos + 3 + length + 2
            if end > len(stream):
                failures["truncated_xmodem_candidate"] += 1
            elif binascii.crc_hqx(stream[pos + 3 : end - 2], 0) != int.from_bytes(
                stream[end - 2 : end], "big"
            ):
                failures["xmodem_crc_candidate"] += 1
            else:
                data = stream[pos + 3 : end - 2]
                blocks.append(
                    {
                        **locate(spans, pos),
                        "end_offset": end,
                        "sequence": stream[pos + 1],
                        "block_size": length,
                        "payload_sha256": hashlib.sha256(data).hexdigest(),
                        "starts_with_MSTR": data.startswith(b"MSTR"),
                    }
                )
                consumed.append((pos, end))
                pos = end
                continue
        pos += 1
    return {
        "frames": frames,
        "blocks": blocks,
        "consumed": consumed,
        "candidate_failures": dict(failures),
    }
