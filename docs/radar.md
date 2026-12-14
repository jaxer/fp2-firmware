# Radar firmware

The radar chip (TI IWR6843) has its own 8 MiB flash; ESP32 installs, updates and backups never touch
it. Everything here is optional: the factory radar applications work.

- **Loader.** Runs after the TI ROM and the factory first stage; picks an application, validates it
  (CRC, not a signature), loads the cores, receives new releases.
- **Applications**, one per scene: normal (3), fall (8), sleep (9), each MSS + DSS + BSS. The BSS and
  the fall model are not in this repository; they come from your unit's backup.
- **Factory applications** stay installed as fallback.

## Flash map

| Region (end exclusive) | Content | Written by |
| --- | --- | --- |
| `0x000000–0x030000` | First stage | Never written |
| `0x030000–0x038000` | Scene selector, settings, zones, calibration | Radar application |
| `0x040000–0x2c0000` | Factory applications (fallback); normal ends at `0x100000` | Never written |
| `0x2c0000–0x2d2000` | Loader | Factory updater, first install only |
| `0x2d2000–0x540000` | Update bank: applications, second loader `0x380000`, marker `0x510000` | Factory updater |
| `0x540000–0x550000` | Release journal, 2,048 rows of 32 bytes | Loader, application |
| `0x550000–0x6a0000` | Release bank A: normal, fall, sleep at `+0x10000`, `+0x80000`, `+0xe0000` | Release upload |
| `0x6a0000–0x7f0000` | Release bank B, same layout | Release upload |

## How a release is selected

A release is one bank plus one journal row named by its generation number (1–2048). Each generation
is used once, failed trials included.

1. Upload fills the bank the radar is not running from, verifies it, writes the bank header, then the
   journal row; that last write arms the trial.
2. On the next reset the loader marks the attempt in the journal, then starts the release.
3. The ESP32 resets the radar and polls health once a second. Two replies with the new generation and
   an advancing frame count within 30 s confirm it; otherwise it resets once more. An unconfirmed
   release is never retried: the loader boots the previous confirmed release, else a factory
   application.

## First install

**Both steps write radar flash through the factory updater, which erases before it receives. An
interrupted transfer can leave the radar unbootable; recovery then needs an external flash
programmer. Keep power stable.** Only the one factory radar version the tools recognise is supported.

1. **Helper** (wired, adapter as in [install.md](install.md)). Adds a memory-read command to the
   factory normal application. The zone editor's read-back and the radar flash dump need it.

   ```sh
   python3 project.py radar helper prepare .tools/factory.bin
   python3 project.py esp32 bridge
   uv run --with esptool==5.6.0 --with pyserial==3.5 python project.py radar helper install \
     --execute --accept-risk --port PORT --backup .tools/factory.bin --output .tools/radar-install.json
   ```

   Then run `inspect` (same options, without `--accept-risk`), and `dump` with
   `--dump .tools/radar-flash.bin`: that file is your radar backup. Each run needs a new `--output`.
   Needs `arm-none-eabi-gcc` and a completed ESP32 build. Omit `--execute` to see the plan.
2. **Loader** (over Wi-Fi). Build the loader, then an ESP32 image bound to this one unit:

   ```sh
   python3 project.py build loader --output .tools/project/loader
   mkdir -p esp32/profiles/.loader-install
   python3 project.py radar loader-overlay --esp32-backup .tools/factory.bin \
     --radar-backup .tools/radar-flash.bin --stage .tools/project/loader/stage.mstr --mac ESP32_BASE_MAC \
     --output esp32/profiles/.loader-install/fp2_loader_install_image.h
   python3 project.py esp32 build -- --loader-install --name NAME --friendly-name "FRIENDLY NAME"
   ```

   Installing `.tools/loader-install-firmware/fp2-esp32.bin` writes nothing to the radar. Call
   `prepare_loader_install`, wait for `prepared_no_radar_writes` on the **Loader install** sensor, then
   call `start_loader_install`; success is `bank_verified_radar_reporting`.
   `radar_reporting_bank_readback_unconfirmed` means the radar runs under the new loader but the
   read-back timed out. This image has no room for the radar firmware: continue with the update below.

   Units with the older factory first stage are refused by `loader-overlay`: that stage starts the
   new loader as soon as its header is written, so a transfer interrupted during the first seconds
   leaves no factory fallback and needs a wired restore. `--accept-older-first-stage` takes that risk.

## Update over Wi-Fi

Needs the loader (first install above). The released ESP32 image carries the radar firmware and
installs it itself; on a radar without the loader it asks and stops, writing nothing. An own build:

```sh
python3 project.py build all
python3 project.py package --vendor-bundle BUNDLE
python3 project.py esp32 build -- --radar-recovery --radar-firmware .tools/project/package/radar-firmware.bin
```

OTA the resulting image (`.tools/radar-recovery-firmware/`), then press **Install** on the
**Radar firmware** update entity in Home Assistant (or call the action `install_radar_firmware`). It
shows the radar's reported version (`factory 101`, or a plain number for these applications) against
the embedded one, with progress. The **Radar firmware state** sensor ends in:

- `installed`: the new release ran and was confirmed.
- `rolled_back`: it did not confirm; the previous release runs again.
- `up_to_date`: the radar already reports the embedded version; nothing was written.
- `failed:<reason>`: nothing is retried. Before the transfer ended the radar is reset back to its
  application (`no_loader`: this unit has no loader of ours).

The same flow works whether the radar runs our application, a factory application under the loader,
or nothing bootable. Bump the firmware version for every build you want offered: the entity compares
versions, not contents. The host actions `upload_radar_release` and `start_radar_trial` still exist
for bench work (`project.py radar upload`, `project.py bench`).

## Recovery and diagnostics

- **Bad release:** nothing to do. The trial rolls back by itself.
- **Back to the factory application** (release 1001+): call the action `use_factory_radar_firmware`.
  The application erases the header sector of both release banks and the ESP32 resets the radar; the
  loader then finds no release and boots the factory application. The loader and the journal stay, so
  **Install** on **Radar firmware** brings our firmware back with the next generation.
- **No application answers:** the loader listens for 350 ms after every reset and keeps listening when
  nothing boots. pressing Install on the **Radar firmware** entity resets the radar, holds the loader and
  installs to it. `reset_radar` pulses the reset line (ESP32 GPIO13).
- **Loader damaged or silent:** only an external SPI flash programmer helps. Hold the radar in reset
  (`hold_radar_reset`), write back a full 8 MiB image of this unit, verify.
  `project.py bench --device PROFILE restore` does this with flashrom ([development.md](development.md#bench)).
- **Observe a unit:** `project.py bench --device PROFILE status --seconds 15`.

## Limits

- Loader and releases have run on one bench unit; recovery from an interrupted install is unverified.
- A confirmed trial proves frames are processed, not detection quality.
- Release 1000 answers neither the factory read-back nor the 1001 one: update it so the zone editor
  can read back.
  Fall and sleep limits: [architecture.md](architecture.md#known-limitations).
