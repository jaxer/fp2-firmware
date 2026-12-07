# Radar protocol

This document describes the boundary between the ESP32 host and the retained radar firmware. It distinguishes recovered wire behavior from behavior implemented by this project. Meanings marked *(ng)* come from the [esphome_fp2_ng protocol notes](https://github.com/JameZUK/esphome_fp2_ng/blob/main/docs/protocol.md), which read them from the FW1 (Zone Detection) radar image and stock ESP32 app; this project reimplements them and has not re-derived each one. See [architecture](architecture.md), [radar integration](radar.md), [installation](install.md), [Home Assistant](home-assistant.md), and the [research notes](research.md).

## Framing and typed values

The stock host configures UART at a nominal 921600 baud. Physical timing and clock-divider behavior must be checked separately for each implementation.

| Offset | Field |
| --- | --- |
| 0–2 | Sync/version: `55 00 01` |
| 3 | Sequence byte |
| 4 | Operation |
| 5–6 | Payload length N, unsigned big-endian |
| 7 | Header checksum: negative sum of bytes 0–6, modulo 256 |
| 8–8+N−1 | Payload |
| 8+N–9+N | CRC16/MODBUS, low byte first |

Total length is N+10. CRC covers the complete header, including its checksum, and payload; reflected polynomial 0xA001, initial 0xFFFF. The stock host accepts payloads up to 2048 bytes. Frame integrity does not validate nested lengths.

| Operation | Payload and role |
| --- | --- |
| 1 | Two-byte attribute ID only; query in either direction |
| 2 | Typed attribute write |
| 3 | Acknowledgment/status |
| 4 | Typed response or incoming value |
| 5 | Unsolicited typed report on established producer paths |

Typed payloads start with `attribute:u16be, tag:u8`.

| Tag | Value encoding |
| --- | --- |
| 0 | One-byte scalar |
| 1 | Two-byte scalar, big-endian |
| 2 | Four-byte bit pattern, big-endian; signedness belongs to the consumer |
| 3 | No value in the host serializer; rejected by the inspected main-radar typed parser |
| 4 | One-byte Boolean; stock parsing normalizes nonzero to 1 |
| 5, 6 | `length:u16be`, then unmodified bytes; no implicit string encoding |

Tag 7 is a host-table wildcard, not an established wire encoding. Implement strict tag-specific lengths and container bounds: stock parsers have incomplete checks that should not be reproduced.

Normal status ACKs carry `attribute:u16be, tag 0, status:u8`; zero indicates the inspected success convention. A VOID ACK is not equivalent. Host replies can echo a request sequence, but radar responses do not universally do so. Sequence alone cannot identify every transaction; duplicate/retry semantics are incomplete. Logger-only unsupported branches may still reach success handling, so an ACK proves neither feature support nor persistence.

## Important attributes

IDs below are hexadecimal. Types describe established reports or canonical constructions, not proof that the stock setter rejects every alternative tag.

| ID | Purpose | Important boundary |
| --- | --- | --- |
| 0101, 0102 | Identity/version queries; 0102 also reports heartbeat/version | Version byte is not a unique complete firmware identity |
| 0103 | Motion/event code | *(ng)* 0 targets appeared, 1 all targets gone, 7 a target came within the 0106 distance + 1 m, 6 it moved back out. Not a general occupancy Boolean |
| 0104 | Room presence; query returns op4/tag 0, changes report op5 | Preferred native room state |
| 0105 | Monitoring mode | Separate from 0116. *(ng)* 0 default, 1 left/right; stock range 0–1 |
| 0106 | Proximity setting | Setter stores 3 − input. *(ng)* 0 far, 1 medium, 2 close; stock range 0–2; sets the 0103 6/7 distance |
| 0111 | Global sensitivity | Mode-dependent constraints and DSP effects |
| 0112 | Target-report enable | Value1 enables the recovered report path; no getter established |
| 0113 | Background-learning action | Input value ignored; starts the 50-pass survey that reports 0125, then 80-pass learning; completion is 0113/op5/tag 4/true. esphome_fp2_ng instead calls 0113 a reset of absence state and gives the 50-frame 0125 survey to 0139; this project's emulation against stock captures supports the reading here |
| 0114 | Native zone mask | Tag 6 body: zone byte plus40 mask bytes |
| 0115 | Packed native-zone event | Tag 1: zone ID followed by an event byte. *(ng)* 01 enter, then 0142 = 1, then 04; 02 last person left, then 0142 = 0, then 08; 10/20 a target entered/left the zone's approach margin (needs 0153), not occupancy |
| 0116 | Operating/scene mode | Persistent transition can reset radar; query can mutate runtime mode. *(ng)* 3 Zone Detection (FW1), 8 Fall (FW2), 9 Sleep (FW3); 5 is accepted and LIKELY a ceiling zone mode |
| 0117 | Target snapshot | Op5/tag 6; format below |
| 0120, 0143 | Host-supplied tilt/installation state | Reverse queries require real calibrated sensor values; 0143 is not a harmless radar read probe. *(ng)* 0143: 0 up, 1 up tilt, 2 up tilt reversed, 3 side (wall), 4 side reversed, 5 down, 6 down tilt, 7 down tilt reversed, 8 invalid |
| 0122 | Coordinate reversal | *(ng)* Mirrors X: 0 off, 1 always, 2 only while 0143 is 4 or 7. Applies at runtime and starts a new track |
| 0127 | Radar update trigger | Leads to a separate raw transfer and destructive flash operations |
| 0128 | Radar temperature query/response | Tag 1; physical interpretation incomplete |
| 0142 | Native-zone occupancy | Op5/tag 1: zone ID then 0/1 state; no initial snapshot getter established |
| 0149 | Automatic-edge result | Op5/tag 6, 40-byte candidate mask |
| 0150 | Automatic-edge action | False-valued input is not a cancellation command |
| 0151, 0152 | Per-zone sensitivity/type | Canonical tag 1: zone in high byte, setting in low byte. 0152 is the index of the Aqara app's zone type; *(ng)* the radar acts only on 39, Bed (see below) |
| 0153 | Selected close/away events | Wire low byte 0 disables this event pair; nonzero enables it; occupancy remains active |
| 0154 | Posture change by track | *(ng)* Op5/tag 1: tracker slot 0–9 in the high byte, posture (1 sitting, 2 standing) in the low byte; sent only on a change and only while 0157 is on |
| 0157 | Posture-report enable | *(ng)* Tag 4 true runs the FW1 posture classifier and enables 0154; without it 0117 byte 12 stays at its start value 2. Written by `enable_posture_reports` |
| 0160 | False-target deletion action | Distinct from deleting a zone; not a routine cleanup policy. *(ng)* The value is a tracker slot 0–9 |
| 0170 | Wall/corner selector | Changes classifier bounds. *(ng)* 1 wall (X −400…+400, Y 0…1000 cm), 2 left corner (X −300…+400, Y 0…700), 3 right corner (X −400…+300, Y 0…700) |

*(ng)* People counting in FW1 is behind separate enables: 0162 turns on 0164 (live total, tag 2), 0165 (60 s peak) and 0175 (per-zone peak, zone in the high byte); 0158 turns on 0166 (new tracks since the last report) and the entries field of 0155; 0172 the dwell field of 0155; 0173 walking distance 0174 (cm). 0163 is a pet filter that forces 0111 to 3 while on. This project does not send these enables.

Fall, sleep, counting and diagnostic families have additional mode-dependent attributes. A dispatch entry or reference enum alone is insufficient to expose them as supported controls.

## Zones, overlap and persistence

A raw mask is 20 rows × 16 columns = 40 bytes; *(ng)* each cell is 0.5 m × 0.5 m, so the grid covers 8 m across and 10 m out, row 0 nearest the sensor and column 0 on the X = +400 cm side. Cell index is `16*row+column`; byte `index>>3`, bit `7-(index&7)`. This storage layout does not establish meters, mounting orientation or a floor-plan origin. The native classifier uses half-unit cells with strict bounds that vary by mounting selector.

Native 0114 accepts configurable IDs 1–30. A zero mask deletes that zone. **ID 0 clears all native zones and special maps.** Equal geometry is a no-op. Creating/deleting a zone resets sensitivity/type/close-away state to 3/0/0; a changed nonempty-to-nonempty edit preserves these properties and cached report state.

One eligible target may occupy multiple overlapping zones. Upstream sensitivity/type selection instead uses the first matching active zone. Editing and boot reconstruction can change list order, so overlap does not provide a stable priority setting.

Raw masks and parameters persist independently:

| Logical radar storage offset | Record body |
| --- | --- |
| 0x31000 | General settings, active flags, parameters and learned background: 3000 bytes |
| 0x32000 | All 32 raw mask slots: 1280 bytes; this does not expand the configurable ID range |
| 0x33000 | Proximity/edge map: 40 bytes |
| 0x34000 | Entry/exit labeling map: 40 bytes |
| 0x35000 | Interference map: 40 bytes |
| 0x37000 | Fall blind-zone map: 40 bytes |

Records include a two-byte checksum and transfers round to eight-byte units. Deferred countdowns run on tracker-processing passes, not seconds. Separate records have separate countdowns; no atomic configuration transaction is established. A final retry may return without readback, and invalid-map checksum paths can continue into restoration. An ACK or elapsed delay cannot certify durability.

Native zone events are authoritative for native occupancy. Start unknown after reconnect until genuine state arrives; silence is not vacancy. Reading, editing and restoring an existing installation requires genuine current geometry, parameters and special maps plus a validated restore path. ESP32 app backup alone does not preserve radar settings. Host-only aliases and display regions are separate from native writes.

## Zone types (0152)

*(ng)* 0152's low byte is the index of the Aqara app's zone type in the stock ESP32 table; the app's own list gives the names. Index 0 is no type; 1, 8, 12, 18, 22, 26, 29, 32 and 35 are category rows the app does not offer.

| Index | Aqara ID | Name |
| --- | --- | --- |
| 2 | 1.1 | Television |
| 3 | 1.2 | Sofa |
| 4 | 1.3 | Fitness |
| 5 | 1.4 | Entertainment |
| 6 | 1.5 | Reading |
| 7 | 1.6 | Storage |
| 9 | 2.1 | Cloth drying |
| 10 | 2.2 | Green plant |
| 11 | 2.3 | Leisure |
| 13 | 3.1 | Dressing table |
| 14 | 3.2 | Closet |
| 15 | 3.3 | Desk |
| 16 | 3.4 | Deck chair |
| 17 | 3.5 | Wardrobe |
| 39 | 3.6 | Bed |
| 19 | 4.1 | Dining table |
| 20 | 4.2 | Refrigerator |
| 21 | 4.3 | Wine cabinet |
| 23 | 5.1 | Shower |
| 24 | 5.2 | Bathtub |
| 25 | 5.3 | Toilet |
| 27 | 6.1 | Wash basin |
| 28 | 6.2 | Cooking |
| 30 | 7.1 | Conference table |
| 31 | 7.2 | Negotiation |
| 33 | 8.1 | Office cubicle |
| 34 | 8.2 | Rest |
| 36 | 9.1 | Stairs |
| 37 | 9.2 | Corridor |
| 38 | 9.3 | Intersection |

The FW1 radar acts only on 39, Bed: in a Bed zone at zone sensitivity 3 a person who walked in is kept however long they give no points, and the stationary-ghost rule does not apply. Every other type behaves as no type.

## Target records and freshness

0117's container body is `count:u8` followed by count records of 14 bytes. Its declared body length must equal `1+14*count`. An empty list is valid. Observed counts do not establish a maximum hardware capacity.

| Record bytes | Field (decoder name) | Interpretation |
| --- | --- | --- |
| 0 | `slot` | Tracker slot 0–9 *(ng)*; reused between people, so not a person ID. Also the key of 0154 and the value 0160 takes |
| 1–2 | `x_cm` | Signed big-endian, metres × 100: cm across the sensor face; +400 is grid column 0 |
| 3–4 | `y_cm` | Signed big-endian cm out from the sensor; clamped ≥ 0 in mode 3 *(ng)* |
| 5–6 | `z_raw` | Zero in the inspected constructor |
| 7–8 | `speed_cm_s` | Big-endian planar speed magnitude × 100, cm/s *(ng)*; not a signed velocity |
| 9–10 | `snr_raw` | Big-endian scaled internal SNR statistic; not established dB |
| 11 | `status` | Tracker/status byte; 0 normal, nonzero influences native eligibility (and carries a class while 0163 is on) |
| 12 | `posture` | Temporally voted pose when status is 0, otherwise 255. *(ng)* 1 sitting, 2 standing or walking |
| 13 | `zone` | First matching native raw-zone ID at the serialized position; 0 means none |

*(ng)* Posture: every new track starts at 2 and votes tie to 2 (agreeing with this project's reconstructed vote), so without 0157 every track reads standing. With 0157 the FW1 classifier works on changes in the head-height estimate and displacement over a 25-frame window, then a 56-frame majority vote: sitting shows about 4 s after sitting down, standing within a fraction of a second. On a wall mount it detected each sit-down but often returned to standing within 1–22 s while the person stayed seated, so treat sitting as a hint. Confidence percentages are not reported. The reported zone ID is not exclusive occupancy and does not replace0142. Native eligibility filtering occurs after snapshot serialization, so displaying every reported track cannot exactly reconstruct native occupancy.

Stable-count positions are normally serialized once per five report-processing passes; a count change can report sooner. Native zone processing runs between snapshots. This is not a fixed-frequency guarantee or a measurement of physical motion-to-light latency.

Tracks may retain held positions and survive missed or rejected updates. Counter/history/geometry rules govern cleanup, including a qualified nearby-track veto without an independent elapsed-time ceiling in that branch. An unmoving reported target is not automatically false. Missing/stale data should become unknown or disappear from the live view, rather than become fabricated vacancy. Fresh packet receipt does not prove a fresh physical observation for each target.

Learning and automatic-edge actions reset tracking state and use processing-pass countdowns. Background learning emits completion after 80 eligible passes once armed; automatic-edge runs for 181 eligible passes and returns 0149. Actions can share scratch state; retries, cancellation and interruption recovery are not established. Completion reports precede deferred persistence.

## Radar update boundary

The researched stock process stages a bundle, sends 0127, accepts its ACK, resets the radar and hands UART reception to raw XMODEM. The installed first-stage bootloader owns the actual receiver; staged bootloaders are different artifacts.

The inspected receiver supports 128-byte SOH and 1024-byte STX packets, sequence/complement checks and CRC16-XMODEM (polynomial 0x1021, initial0; CRC high byte first). It can fall back to checksum mode. Data is programmed sequentially into a fixed selected bank, under a 0x280000-byte ceiling; normal transport CRC and update CRC are different algorithms.

**Bank erasure happens before readiness `C`.** The normal update window is 0x2c0000–0x53ffff; an explicit backup-update branch instead targets 0x40000–0x2bffff, including factory applications. Boot-record state influences that choice. EOT is ACKed before the final buffered tail is programmed, and inspected flush calls do not propagate every writer result. The host sender also treats CAN as success in its finishing state.

Transport success is therefore insufficient update acceptance. Image validation, selected-bank identity, boot/version response, compatibility and independent recovery remain separate checks. This research is not a public updater implementation or a power-loss recovery guarantee. ESP32 installation/OTA is a separate boundary described in [installation](install.md).

## Project monitor extension

This is an added protocol, not a stock vendor command. It uses operation 1 with
attribute `0102` and a magic signature so unrelated queries follow the original
handler. Addresses are big-endian and each request handles at most 128 bytes.

```text
Request payload: 01 02 46 50 32 MODE 01 ADDRESS:u32be COUNT:u8 [DATA]
Response:        01 02 05 LENGTH:u16be
                 03 MODE STATUS ADDRESS:u32be COUNT:u8 [DATA]
```

`46 50 32` is ASCII `FP2`. Request version is 1; response protocol version is 3.
`MODE` is ASCII `M` (mapped memory read), `W` (aligned RAM write), `S` (SFDP read),
or `J` (JEDEC). Status zero means the bounded operation returned, not independent
hardware-success proof. Legacy `R` is rejected. Response sequence is not used as
an authentication or freshness guarantee; mode/address/count must correlate.

Reads permit RAM `00000000..00040000`, `08000000..08030000` and mapped QSPI
`c0000000..c0800000` (exclusive ends). The host further bounds QSPI by actual SFDP
capacity. Writes permit RAM only, require 8-byte alignment, are at most 32 bytes,
and exclude monitor code/active handler storage except its owned scratch region.
No arbitrary MMIO or flash-write command is present. See [radar tools](radar.md)
for installation and acquisition boundaries.
