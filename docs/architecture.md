# Architecture

The FP2 holds an ESP32 and a TI IWR6843AOP radar SoC (3 TX, 4 RX, 60 GHz). Boot, release banks and
recovery are in [radar.md](radar.md); the wire protocol is in [protocol.md](protocol.md).

```text
HA <-ESPHome API-> ESP32 <-UART-> MSS (Cortex-R4F) <-mailbox + shared buffers-> DSS (C674x, 600 MHz)
                                  MSS <-radio commands-> BSS (TI binary) -ADC-> DSS
```

- The ESP32 never touches radar memory. A DSS buffer belongs to the MSS until it acknowledges; the
  two 2,600-byte point banks alternate. Mailbox channel 7 carries radio lifecycle commands.
- The loader selects one of three application packages (normal, fall, sleep) at boot.
- Layering is enforced on `#include` edges by `tests/radar/test_layer_dependencies.py`:
  `contracts` <- `dsp` <- `perception` <- `platform` <- `apps`; `loader` may include only `contracts`
  (`loader/platform` also `radar/platform`). `radar/dsp/capon/internal` is built only through
  `dss_angle.c`, `radar/perception/tracking/internal` only through `radar.c`, in a fixed order.

## Applications

| | Normal | Fall | Sleep |
| --- | --- | --- | --- |
| Frame period | 100 ms | 100 ms | 70 ms |
| Chirps per frame | 3 TX x 72 loops, TDM | same | 3 x 48, phase-coded (BPM) |
| Chirp period | 80 us | 80 us | 40 us |
| ADC samples / range FFT | 256 / 256 | 256 / 256 | 96 / 128 |
| Range bins, step | 212, 0.0499 m | 80, 0.0499 m | 128, 0.0632 m |
| Range FFT on | DSS, per chirp | DSS, per chirp | HWA, driven by MSS |
| Angle grid | 203 az x 107 el, +-76 / +-40 deg | 172 rows, 1 deg | 187 x 27, +-70 / +-20 deg |
| Point cap per frame | 130 | 130 | 150 hits, 750-point result |

- **Normal.** Static targets come from a clutter history (eight frames, committed last, after every
  view has read it) plus a supplemental zero-Doppler view: at most four fine projections and one added
  point per frame. A track is not created from static points alone. The MSS tracks up to 10 targets and
  30 zones.
- **Fall.** Dynamic and static views share 1,024 refinement attempts per frame
  (`FP2_DSS_FALL_REFINEMENT_CAP`); later cells are dropped. A CNN runs over the cube; the DSS sends a
  352-byte result.
- **Sleep.** Fifteen of sixteen frames are cloud frames, the sixteenth is a vital frame. CFAR stops at
  33 M cycles after cloud entry and refinement at 34.5 M (an ordered prefix, counted as exhaustion).
  GTRACK acquires a target after at least 30 nearby in-bed points and holds with at least 6. Reports
  (12 bytes) go out about every 91 frames (6.4 s).
- **Respiration:** 3 to 36 per minute accepted, averaged over 30 entries (about 30 s smoothing).
- **Heart rate** is withheld (confidence below 100) when fewer than two receivers agree within 3 bpm,
  the peak lies within `0.5 + 0.125k` bpm of breathing harmonic k = 2..12, the 300-frame (21 s) window
  is not full, the target is not acquired, the motion flag is set, or fewer than three consecutive
  updates agree. The ESP32 shows a rate as unknown unless confidence is 100, and after 20 s without a
  report. Confidence 100 is an evidence code, not an accuracy claim.

## Budgets

| DSS at 600 MHz | Normal / fall | Sleep |
| --- | --- | --- |
| Burst | 17.28 ms | 5.76 ms |
| Left after the burst | 49.6 M cycles | 38.5 M cycles |
| Planning ceiling (75 %) | 37.2 M cycles | 28.9 M cycles |
| Per-chirp deadline | 48,000 cycles | met by HWA + EDMA |

One cube per application, no queue: a frame that starts while the previous one is processed is skipped.
Observed in December 2026: normal median 29.3 M, max 32.4 M cycles; fall max 34.2 M (desk scene). No
worst-case bound exists for any image; no sleep timing for the current build is recorded.

| DSS memory | Address | Size | Free bytes: normal / fall / sleep |
| --- | --- | --- | --- |
| L2 (all code and state) | `0x007e0000` | 252 KiB + 4 KiB stack | 554 / 30,394 / ~50,600 |
| L3 (cubes, histories) | `0x20000000` | 768 KiB | 2,880 / 49,872 / 13,564 |
| HSRAM | `0x21080000` | 32 KiB | 2,048 / 32,768 / 32,064 |

Normal is full: pay for any addition elsewhere and keep at least 0x200 bytes of L2 free (a project
rule, not a build check). Read `dss.map` after every full build. Scratch buffers overlap by lifetime, so
growing one struct can grow several images.

MSS: TCMA `0x00000000` (256 KiB loaded; the second 256 KiB at `0x00040000` is never loaded: capture
staging, sleep heart history), TCMB `0x08000000` 192 KiB with an 8 KiB stack and a 16-byte boot receipt
at the top. Free TCMB: normal 73,800 B, fall 154,576 B. MSS stack depth and worst-case frame time are
unmeasured.

## Invariants

- **Cache and DMA.** Normal/fall mark L3 and HSRAM cacheable (MAR32, MAR33): after EDMA fills the cube,
  write back dirty history, then invalidate, then read; write back before the MSS or DMA reads DSP
  output. Sleep caches L3 only: invalidate each incoming cube, write back before publishing. `volatile`
  does not fix coherence; do not change MAR bits to cure a stale read.
- **Float order is behaviour.** No reassociation or fused multiply-add. Host builds use
  `-O2 -ffp-contract=off`. Rounding uses the project's ties-to-even helper, not `roundf`.
- **Sample layout.** IQ16 is imaginary then real; other complex types differ; normal and fall cubes
  have different layouts. Do not cast between them.
- **The product DSS is built with TI C6000 8.3.13**; only its software pipelining meets the budget in
  L2. Hot kernels use `--opt_for_speed=4`, the rest compile for size (`tools/build/ti.json`). The GNU
  C6x build is for portability only. `MUST_ITERATE`, `UNROLL`, `FUNCTION_OPTIONS` and
  `FUNC_*INLINE` pragmas set schedules and size; removing one can break the deadline or overflow L2.
- **All DSS code stays in L2**; executing from L3 is unsupported.
- **Published units.** Range bin x 0.049941346 m, velocity bin x 0.157957658 m/s; score is
  8 x power / local noise, not dB.
- An unknown or stale ESP32 entity is not a measured vacancy.
- **Wire headers have one owner**: `contracts/`, reached by the ESP32 through
  `contracts/esp32_headers.json`. Do not copy declarations into the component.

## Diagnostics builds

Not product images; each has its own memory map and runs through `project.py bench` with an explicit
device profile. `-DFP2_RADAR_CAPTURE` (normal only) saves evidence to flash that normally holds release
bank B and other packages, so the whole flash must be restored afterwards; `FP2_RADAR_CAPTURE_RAW=1`
also stores the raw cube and blocks acquisition while writing. The flight recorder
(`radar/apps/normal/diagnostics/`) is tied to the MSS image that wrote it. `-DFP2_RADAR_BENCH` adds
cycle-counter stamps around DSS stages.

## Known limitations

- Several people: track identity through crossings and close spacing is not validated.
- Still person, sleep mode: presence is released after about 19 s without motion; someone already
  seated and still may never be acquired without a few seconds of visible movement.
- Heart rate at desk distance (0.8 to 1.5 m): no pulse confirmed, so it is normally withheld.
- Vitals are not validated against a medical reference. Sleep stage is a movement heuristic; a quiet
  awake person can be labelled asleep. Sleep elevation scan is +-20 deg: aim at the chest.
- Fall mode is checked only on a desk. Fans and pets can cause false presence.
