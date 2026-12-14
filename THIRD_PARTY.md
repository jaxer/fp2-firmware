# Credits and third-party notices

- [hansihe/esphome_fp2](https://github.com/hansihe/esphome_fp2): original FP2 ESPHome and UART
  work, and the [flashing guide](https://github.com/hansihe/esphome_fp2/blob/main/FLASHING.md).
- [JameZUK/esphome_fp2_ng](https://github.com/JameZUK/esphome_fp2_ng) (MIT):
  [protocol notes](https://github.com/JameZUK/esphome_fp2_ng/blob/main/docs/protocol.md) for target
  records, posture, event codes, setting enums and zone types. Reimplemented; no code copied.
- [ESPHome](https://github.com/esphome/esphome) (MIT) and
  [ESP-IDF](https://github.com/espressif/esp-idf) (Apache-2.0): build dependencies.
- [Lit](https://github.com/lit/lit) (BSD-3-Clause): bundled into the cards.
  [esbuild](https://github.com/evanw/esbuild) (MIT): card build tool.
- [esptool](https://github.com/espressif/esptool) (GPL-2.0-or-later): flashing tool, not included.
- TI GTRACK 0.112 (BSD-3-Clause, © 2017 Texas Instruments): tracker used by the sleep build.
  Downloaded at build time, not included.
- TI IWR68xx RadarSS firmware (© Texas Instruments): the `radar-firmware.bin` release files contain
  TI's unmodified RadarSS radio image, redistributed under TI's licence for use only with TI
  devices. The licence text is in TI's mmWave SDK 03.06 software manifest:
  <https://dr-download.ti.com/software-development/software-development-kit-sdk/MD-PIrUeCYr3X/03.06.02.00-LTS/mmwave_sdk_software_manifest.html>.

Aqara and Texas Instruments firmware is proprietary and not distributed here. Built radar images
link TI C6000 runtime, newlib and libgcc code and contain vendor bytes; they are not MIT-licensed,
and their notices apply if you distribute them.
