# FP2 Firmware

Local firmware for the **Aqara FP2** presence sensor: ESPHome on the ESP32, an open radar stack for
the TI IWR6843AOP, and Home Assistant cards for zones and live targets. Everything stays on the local
network.

This project is vibe-coded and used primarily for research. It’s completely independent of Aqara.
It comes with no warranties or certifications of any kind. Use it at your own risk.

<p align="center">
  <picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="docs/images/glance.png">
    <img src="docs/images/glance.webp" width="420" alt="FP2 Glance card demo with two moving targets. Arrows show motion, green outlines predict arrivals and dashed amber outlines predict departures.">
  </picture>
</p>

[![Open in HACS](https://my.home-assistant.io/badges/hacs_repository.svg)](https://my.home-assistant.io/redirect/hacs_repository/?owner=jaxer&repository=fp2-firmware&category=plugin)

The cards install from HACS (custom **Dashboard** repository `jaxer/fp2-firmware`). The ESP32
firmware works with the factory radar firmware. [Motion arrows and zone forecasts](docs/home-assistant.md#motion-and-predicted-zones)
require radar firmware 1002 and the matching 0.4.0 ESP32 firmware and cards.
You can restore the factory radar firmware.

- [Install the ESP32 firmware, back up, recover](docs/install.md)
- [Wi-Fi, names and settings after install](docs/onboarding.md)
- [Home Assistant entities, actions, cards](docs/home-assistant.md)
- [Radar firmware: build, install, recover](docs/radar.md)
- [Architecture, budgets, limitations](docs/architecture.md)
- [ESP32 to radar wire protocol](docs/protocol.md)
- [Build, test, contribute, security](docs/development.md)

## Status

| Radar mode | State |
| --- | --- |
| Normal (zones, targets) | Runs on hardware at 10 frames/s |
| Fall | Reports on a desk |
| Sleep | Tracks a seated person, reports respiration; heart rate withheld unless independent receivers agree |

## Credits and licence

[hansihe/esphome_fp2](https://github.com/hansihe/esphome_fp2) did the original FP2 ESPHome and UART
work and wrote the board-access guide.
[JameZUK/esphome_fp2_ng](https://github.com/JameZUK/esphome_fp2_ng) decoded the target records,
posture classes, event codes and zone types used here.

Project code and documentation are [MIT](LICENSE). Dependencies keep their own licences
([THIRD_PARTY.md](THIRD_PARTY.md)). Aqara and TI firmware is proprietary and not distributed here; an
image that contains vendor bytes is not MIT-licensed.
