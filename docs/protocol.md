# Host protocol

One UART at 921600 baud (ESP32 RX GPIO18, TX GPIO19; radar reset GPIO13). The headers are the
reference; this page adds what they do not say.

| What | Where |
| --- | --- |
| Frame layout, CRC, size limits, resync scan | `contracts/radar_host/wire_frame.h` |
| Operation numbers | `contracts/radar_host/wire_constants.h` |
| Attribute IDs and value tags | `contracts/radar_host/normal_attributes.h` |
| Release health and upload messages | `contracts/release/radar_release_wire.h`, `radar_install_wire.h` |
| Memory-read helper | `contracts/radar_host/monitor_protocol.h` |
| ESP32 transmit allowlist | `esp32/components/fp2/uart_policy.h` |

## Frame

`55 00 01 | sequence | operation | length u16be | header checksum | payload | CRC16 low, high`

Header checksum: negated sum of the first seven bytes. CRC16/MODBUS over header and payload; payload
at most 2048 bytes. Typed payload: `attribute u16be, tag u8, value`, big-endian; tags 5 and 6 carry a
`u16be` length before the bytes.

## Who sends what

- The radar sends reports (op 5) unprompted; the ESP32 acknowledges each with op 3, same sequence
  byte, payload `attribute, 00, 00`.
- The ESP32 queries room presence (`0104`, op 1) every `query_interval` (1 s); the radar answers op 4.
- The ESP32 writes settings with op 2; the radar acknowledges op 3 `attribute, 00, status` (0 =
  accepted).
- The radar queries installation angle (`0120`) and orientation (`0143`); the ESP32 answers from its
  accelerometer with the query's sequence byte and reports changes on its own.
- Target reports (`0117`) are off until the ESP32 writes `0112` = boolean 1.

## Timing

- At least 50 ms between ESP32 transmissions, one frame per slot.
- A settings write unacknowledged for 2 s becomes `unconfirmed`; not retried.
- No room-presence reply for `stale_timeout` (5 s) makes presence, zones and targets unknown, not clear.
- The target enable is resent after 10 s without target data, at most every 30 s.
- A pending radar query older than 30 s is dropped. Learning times out after 120 s.
- Release health polled every 1 s, trial deadline 30 s; an upload block reply is awaited 15 s, an
  upload idle for 30 s is abandoned.

## Gotchas

- An acknowledgement proves receipt only; the radar saves later. Verify by read-back.
- Sequence bytes do not pair requests with replies. Match on attribute (helper reads: address and count).
- A CRC-valid frame can carry a malformed payload; check every nested length.
- Zone mask (`0114`): tag 6, body = zone ID byte + 40 bytes. Cell index is `16 × row + column`,
  stored in byte `index >> 3`, bit `7 − (index & 7)`. The ESP32 only sends zone IDs 1–30.
- Target report (`0117`): tag 6, body = count byte + 14 bytes per target; see the table below.
- `esphome.fp2_targets` forwards that whole typed payload as `payload_hex` (`01 17 06 …`).
- Release (`f250`) and upload (`f251`) frames are answered only by the loader and source-built
  applications; helper reads only by the factory normal application with the helper.
- Scene writes (`0116`) can reset the radar and the factory update trigger (`0127`) erases flash; the
  normal ESP32 profile sends neither.

## Attribute meanings

Observed on the factory normal firmware. *(ng)* rows come from the
[esphome_fp2_ng protocol notes](https://github.com/JameZUK/esphome_fp2_ng/blob/main/docs/protocol.md)
and were not all re-checked.

| Attribute | Meaning |
| --- | --- |
| `0103` | Motion event *(ng)*: 0 targets appeared, 1 all targets gone, 7 a target came within the `0106` distance + 1 m, 6 it moved back out. Not an occupancy flag |
| `0105` | Detection direction: 0 generic entry/exit, 1 left/right |
| `0106` | Proximity *(ng)*: 0 far, 1 medium, 2 close. The radar stores 3 − value |
| `0113` | Start background learning (value ignored): a 50-pass survey reported as `0125`, then 80 passes; completion is `0113` op 5, tag 4, true |
| `0115` | Zone event, zone ID then event byte *(ng)*: 01 enter, 04 after `0142` = 1; 02 last person left, 08 after `0142` = 0; 10/20 a target entered/left the approach margin (needs `0153`) |
| `0116` | Operating mode *(ng)*: 3 zone detection, 8 fall, 9 sleep. A write can reset the radar; a query can change the runtime mode |
| `0120`, `0143` | Installation angle and orientation supplied by the ESP32. `0143` *(ng)*: 0 up, 1 up tilt, 2 up tilt reversed, 3 side (wall), 4 side reversed, 5 down, 6 down tilt, 7 down tilt reversed, 8 invalid |
| `0122` | Mirror X *(ng)*: 0 off, 1 always, 2 only while `0143` is 4 or 7. Starts a new track |
| `0151`, `0152` | Zone sensitivity and zone type: zone ID in the high byte, setting in the low byte |
| `0154` | Posture change *(ng)*: tracker slot in the high byte, 1 sitting or 2 standing in the low byte; only while `0157` is on |
| `0157` | Posture enable, tag 4 true. Written by `enable_posture_reports` after every `0112` enable |
| `0160` | Delete a false target; the value is a tracker slot 0–9 *(ng)* |
| `0170` | Room placement *(ng)*: 1 wall (X −400…+400, Y 0…1000 cm), 2 left corner (X −300…+400, Y 0…700), 3 right corner (X −400…+300, Y 0…700) |

People counting *(ng)* is behind enables the ESP32 component does not send: `0162` turns on `0164`
(live total), `0165` (60 s peak) and `0175` (per-zone peak); `0158` turns on `0166` and the entries
field of `0155`; `0172` the dwell field of `0155`; `0173` walking distance `0174`. `0163` is a pet
filter.

### Target record (`0117`)

| Bytes | Field | Meaning |
| --- | --- | --- |
| 0 | `slot` | Tracker slot 0–9; reused between people, not a person ID |
| 1–2 | `x_cm` | Signed big-endian cm across the sensor face; +400 is grid column 0 |
| 3–4 | `y_cm` | Signed big-endian cm out from the sensor |
| 5–6 | `vx_cm_s` | Signed big-endian velocity along X in cm/s |
| 7–8 | `vy_cm_s` | Signed big-endian velocity along Y in cm/s |
| 9–10 | `snr_raw` | Internal SNR statistic; not dB |
| 11 | `status` | 0 normal; nonzero affects zone eligibility |
| 12 | `posture` | 1 sitting, 2 standing or walking, 255 when status is nonzero |
| 13 | `zone` | First matching zone ID at that position, 0 for none. Not the same as zone occupancy (`0142`) |

**Breaking change in radar 1002.** Bytes 5–8 previously carried zero and unsigned
speed. The record length is unchanged. Use the radar, ESP32 and card together
from 0.4.0. Mixing versions can show a false direction. Sleep reports leave
both components zero.

In normal mode with target reports enabled, a status-zero track moving at
least 0.30 m/s causes a snapshot of all tracks each pass (nominally 10 Hz).
When motion stops, the radar sends one more snapshot if tracks remain.
At other times it reports every five passes and whenever the target count changes. A missing frame
does not establish vacancy.

### Zone grid and types

Each mask cell is 0.5 m × 0.5 m *(ng)*: 8 m across, 10 m out, row 0 nearest the sensor, column 0 on
the X = +400 cm side.

Zone type (`0152`) is the index of the Aqara app's zone type *(ng)*: 2 television, 3 sofa, 4 fitness,
5 entertainment, 6 reading, 7 storage, 9 cloth drying, 10 green plant, 11 leisure, 13 dressing table,
14 closet, 15 desk, 16 deck chair, 17 wardrobe, 19 dining table, 20 refrigerator, 21 wine cabinet,
23 shower, 24 bathtub, 25 toilet, 27 wash basin, 28 cooking, 30 conference table, 31 negotiation,
33 office cubicle, 34 rest, 36 stairs, 37 corridor, 38 intersection, 39 bed. The factory radar acts
only on 39: in a bed zone at sensitivity 3 a person who walked in is kept however long they give no
points. Every other type behaves as no type.
