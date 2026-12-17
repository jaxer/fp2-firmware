# Home Assistant

## Entities and events

Entity IDs assume node `fp2`; a unit named `fp2-2` gives `fp2_2`, the default `fp2-XXXXXX` gives
`fp2_xxxxxx` ([onboarding.md](onboarding.md)). Native ESPHome integration; no MQTT or cloud.

- `binary_sensor.fp2_room_presence`, `binary_sensor.fp2_native_zone_N_occupancy` (N = 1–30, unknown
  until the radar reports that zone), `binary_sensor.fp2_radar_traffic`, `sensor.fp2_radar_target_count`,
  `sensor.fp2_illuminance`, `light.fp2_board_rgb`.
- `event.fp2_board_button_gestures`: `single_click`, `double_click`, `triple_click`, `five_clicks`,
  `ten_clicks`, `long_hold`, `boot_double_click`.
- Diagnostic entities are disabled by default. Sleep entities exist only in builds that include
  `esp32/profiles/fp2-sleep-interface.yaml` (such as the radar recovery profile); a rate is unknown
  when unconfirmed or stale for 20 s. Not a medical device.
- `update.fp2_radar_firmware` (radar recovery image built with `--radar-firmware` only): the radar's
  software version against the firmware embedded in the ESP32 image; Install writes it to the radar
  ([radar.md](radar.md#update-over-wi-fi)). `sensor.fp2_radar_firmware_state` shows the outcome.
- Live targets arrive as the event `esphome.fp2_targets` (`node`, `source`, `sequence`, `count`,
  `payload_hex`, `approaching`, `leaving`). The integration option "allow the device to perform Home Assistant
  actions" must be on.

### Motion and predicted zones

Use the 0.4.0 cards and ESP32 firmware with radar firmware 1002. Earlier
radar versions use a different [target format](protocol.md#target-record-0117)
and can give misleading directions.

The arrow shows where a target would be in **one second** at its current
velocity. The target panel shows the signed X and Y components in cm/s.
The ESP32 looks **two seconds** ahead for possible arrivals. A zone can
turn green before the arrow reaches it.

| Text sensor | Map | Meaning |
| --- | --- | --- |
| `sensor.fp2_approaching_zones` | Solid green | A target could enter the zone within two seconds. |
| `sensor.fp2_leaving_zones` | Dashed amber | A target is heading out and no other target appears to be staying or arriving. |
| `sensor.fp2_prelight_zones` | — | A temporary request to switch on lights. Each zone expires 1.5 seconds after its last request. |

Each sensor reports comma-separated zone numbers or `none`. For example,
use `{{ '3' in states('sensor.fp2_prelight_zones').split(',') }}` to match
zone 3 without matching zone 13. The target event carries the first two
lists as `approaching` and `leaving`.

**Arrivals.** Starting with the first normal report at 30 cm/s or faster,
the ESP32 samples the path every 100 ms along the center and both edges.
The edges spread to 30 cm on each side. Any new zone the path crosses
counts, including shared cells. Several zones can light up at once.
A turn from a shared cell toward the unshared part of a zone can request
light even if the target is already inside that zone.

**Departures.** The direct path must be outside the zone at both 0.8 and
1 second. Two consecutive reports from the same tracker slot must agree
within 250 ms. Both maps hide arrows and forecasts after 500 ms without a
fresh report. Changing the zone geometry clears pending requests.

**Lighting.** Use the prelight list to switch on a light early. If the
request expires before anyone arrives, release that temporary light.
Once occupied, let the native presence sensor and the usual off delay
control the light. A departure forecast alone cannot establish vacancy.
The firmware leaves switching to Home Assistant.

## Actions

Called as `esphome.<node>_<action>`, e.g. `esphome.fp2_fp2_zone_mask`. IDs are decimal. A mask is 80
hex characters: 20 rows × 16 columns, one bit per cell.

| Action | Fields |
| --- | --- |
| `fp2_zone_mask` | `zone_id` 1–30, `mask_hex`. An all-zero mask deletes the zone |
| `fp2_special_map` | `attribute_id` 263 (boundaries/exclusions), 265 (entrances/exits) or 272 (interference sources), `mask_hex` |
| `fp2_scalar` | `attribute_id` 262 (proximity, 0–2), 273 (sensitivity, 0–3), 290 (coordinate rotation, 0–2) or 368 (room placement, 0–3), `value` |
| `fp2_zone_property` | `attribute_id` 337 (sensitivity, 1–3), 338 (type, 0–39) or 339 (close/away events, 0/1), `zone_id`, `value` |
| `fp2_start_learning` | `attribute_id` 275 (background) or 336 (automatic edge) |
| `fp2_read_configuration` | `attribute_id`, `zone_id`; returns a response. Both 0 returns ESP32-side status only |
| `fp2_read_all_configuration` | Radar 1001+: every zone, scalar and mask in one request; returns `payload_hex` (layout in `contracts/release/radar_readback_wire.h`) |

One command is queued at a time; a busy or invalid request is rejected, not retried. An
acknowledgement means receipt, not that the radar applied or saved it: read back. On radar firmware
1001 and later the card reads the whole configuration in one request, and the ESP32 reads each
zone's occupancy at startup the same way; factory applications are read item by item.

## Cards

Install from HACS (badge in the [README](../README.md): custom **Dashboard** repository
`jaxer/fp2-firmware`). Reload the browser after an update; the console prints
`FP2 local cards <version>`.

From source: `python3 project.py card install`, `python3 project.py card build`, copy
`ha-card/dist/fp2-local-card.js` to `/config/www/fp2-firmware/` and add the module resource
`/local/fp2-firmware/fp2-local-card.js?v=1` (bump `v=` per update).

Create an empty storage-mode dashboard with URL `fp2-cache` first: both cards cache the radar
configuration there. Admins can refresh and save; the compact card only reads.

```yaml
type: custom:fp2-local-card      # full editor; best in its own panel dashboard
node: fp2
entity_prefix: fp2
service_prefix: fp2
cache_dashboard: fp2-cache
```

The compact map is `type: custom:fp2-glance-card` with the same keys except `service_prefix`. Shown
values are defaults. Optional: `title`, `language` (`en`/`ru`), `read_only`, and on the compact card
`editor_path` (default `/fp2-local/control`). If entity IDs differ, set `entity_prefix` to the part
before `_room_presence`. `node` must equal the `node` field of the target event.

## Posture

Posture comes from the factory radar's sitting/standing classifier, which runs only with
`enable_posture_reports: true` (on in `esp32/profiles/fp2-base.yaml`; needs `enable_target_reports`);
otherwise every target reads standing. A `posture:` entry under a native zone adds the text sensor
`Native zone N posture` (disabled by default): `empty`, `standing` if any track in the zone stands,
else `sitting`, `unknown` while occupied without a classified track. Where zones overlap only the
lowest zone ID gets a posture. Sitting often flips back to standing; treat it as a hint.

## Editing zones

1. Choose **Refresh from radar** once (about a minute); later openings use the cache. Refresh again
   after changes made elsewhere.
2. Select a zone, edit, apply. The edit counts only after matching read-back.
3. Fan or curtain: draw the smallest useful interference-source map over it. Background learning:
   clear the room of people and pets, leave the nuisance running, start, wait for the completion
   status. It is never started or retried automatically.

Read-back needs the radar helper and the factory normal application ([radar.md](radar.md)). Deleting
individual false targets is not offered. Track IDs are not person identities and a cached
configuration is not live state.
