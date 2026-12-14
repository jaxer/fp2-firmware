# Onboarding

The released ESP32 image is the same file for every unit. What differs per unit lives in a small
settings store that the image keeps itself: two 4 KiB sectors at the top of the 16 MiB flash
(0xFFE000), above the factory partitions, blank on factory units. The factory NVS is only read, never
written, so restoring the factory firmware still finds it intact.

| Setting | Comes from |
| --- | --- |
| Wi-Fi network | the captive portal, else the factory firmware's saved network, else a build seed |
| API encryption key | Home Assistant, when it adds the device |
| Node name, friendly name | `set_device_name`; default `fp2-XXXXXX` / `FP2 XXXXXX` from the MAC |
| Native OTA password | `set_ota_password`; until then native OTA is closed |

The **Onboarding** sensor shows the schema and where each setting came from, e.g.
`schema 1; wifi portal; api key stored; ota closed`.

## Wi-Fi

With no stored network, or 90 seconds after the stored one stops answering, the unit opens the open
hotspot **FP2 Setup**. Joining it shows the captive portal; the network chosen there is stored and the
unit joins it. `forget_wifi` erases the stored network and restarts into the hotspot.

## Home Assistant actions

| Action | Effect |
| --- | --- |
| `set_device_name` (`name`, `friendly_name`) | Stores the hostname (lowercase letters, digits, `-`, up to 24) and restarts. Action names and the address follow the new name |
| `set_ota_password` (`password`, 8–64 characters) | Opens the native OTA for `esphome upload` with `FP2_OTA_PASSWORD` set to it |
| `forget_wifi` | Erases the network and restarts into the hotspot |

## Settings and migrations

Each copy of the store carries a schema number. Every boot runs the migration steps from the stored
schema up to the image's (`esp32/components/fp2_onboarding/settings_migration.cpp`) and commits once;
an older image never lowers the schema and ignores keys it does not know. A release that changes a
setting's layout adds the next step there.

Schema 1 takes over what earlier firmware left: a build seed first, then the Wi-Fi network the factory
firmware saved.

## Units on an older, credential-baked build

Images built before the onboarding store carried the network, API key and OTA password inside the
binary and kept nothing on the unit. Moving such a unit to the released image keeps its name and Home
Assistant entry:

1. Build a seeded image from the same `esp32/profiles/secrets.yaml` and name. Never publish it:

   ```sh
   python3 project.py esp32 build -- --radar-recovery --seed --name fp2-2 --friendly-name "FP2 2"
   ```

2. Upload it with the old OTA password (`FP2_OTA_PASSWORD` set to `ota_password` from `secrets.yaml`).
   On first boot it stores the seed: network, API key, OTA password and name.
3. Install the released image: through the **Firmware release** update entity, or with `esphome upload --file`.
   It finds the store filled and changes nothing.
