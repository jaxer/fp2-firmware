import { decodeMask, SCALAR_CONTROLS, SPECIAL_MAPS } from "./protocol.ts";
import type { ZoneConfiguration, MapConfiguration, ScalarConfiguration } from "./types.ts";
export type ConfigurationResult = ZoneConfiguration | MapConfiguration | ScalarConfiguration;

// A RAM observation is not a cache freshness or persistence claim.
export function parseConfiguration(text: string, now: () => number): ConfigurationResult | undefined {
    try {
      const x = JSON.parse(text);
      if (
        x.source !== "radar_ram" ||
        !Number.isInteger(x.observed_ms) ||
        x.observed_ms < 0 ||
        x.observed_ms > 0xffffffff
      )
        return;
      if (x.kind === "zone") {
        if (
          !Number.isInteger(x.id) ||
          x.id < 1 ||
          x.id > 30 ||
          !["active_raw", "sensitivity", "type", "close_away_raw"].every((k) =>
            Number.isInteger(x[k]),
          )
        )
          return;
        decodeMask(x.mask);
      } else if (x.kind === "map") {
        if (!SPECIAL_MAPS.some((s) => s.attribute === x.attribute)) return;
        decodeMask(x.mask);
      } else if (x.kind === "scalar") {
        if (
          !SCALAR_CONTROLS.some((s) => s.attribute === x.attribute) ||
          !Number.isInteger(x.raw) ||
          x.raw < 0 ||
          x.raw > 0xffffffff ||
          !Number.isInteger(x.wire) ||
          x.wire !== (x.attribute === 0x106 ? 3 - x.raw : x.raw)
        )
          return;
      } else return;
      return { ...x, fresh: false, seenAt: now() };
    } catch {
      return;
    }
}

// Layout 1 of the whole-configuration read-back (radar 1001+), see
// contracts/release/radar_readback_wire.h: 30 zones of 44 bytes, 30 zone
// states, 4 big-endian scalar words, 3 masks of 40 bytes.
const READ_ALL_SCALARS = [0x106, 0x111, 0x122, 0x170];
const READ_ALL_MAPS = [0x107, 0x109, 0x110];
const READ_ALL_BYTES = 30 * 44 + 30 + 4 * 4 + 3 * 40;

export function decodeReadAll(
  hex: string,
  observedMs: number,
  now: () => number,
): ConfigurationResult[] | undefined {
  if (typeof hex !== "string" || !/^[0-9a-f]*$/i.test(hex) || hex.length !== 2 * READ_ALL_BYTES)
    return;
  const byte = (offset: number) => parseInt(hex.slice(2 * offset, 2 * offset + 2), 16);
  const span = (offset: number, size: number) => hex.slice(2 * offset, 2 * (offset + size)).toLowerCase();
  const base = { source: "radar_ram", observed_ms: observedMs };
  const items: object[] = [];
  for (let id = 1; id <= 30; id++) {
    const z = (id - 1) * 44;
    items.push({ ...base, kind: "zone", id, active_raw: byte(z), sensitivity: byte(z + 1), type: byte(z + 2), close_away_raw: byte(z + 3), mask: span(z + 4, 40) });
  }
  const scalars = 30 * 44 + 30;
  READ_ALL_SCALARS.forEach((attribute, i) => {
    const raw = parseInt(span(scalars + 4 * i, 4), 16);
    items.push({ ...base, kind: "scalar", attribute, raw, wire: attribute === 0x106 ? 3 - raw : raw });
  });
  const maps = scalars + 16;
  READ_ALL_MAPS.forEach((attribute, i) =>
    items.push({ ...base, kind: "map", attribute, mask: span(maps + 40 * i, 40) }),
  );
  // The same validation as single reads; attributes the card does not edit are dropped.
  return items
    .map((item) => parseConfiguration(JSON.stringify(item), now))
    .filter((x): x is ConfigurationResult => x !== undefined);
}

export const ZONE_PROPERTIES = [
  { key: "sensitivity", attr: 0x151, min: 1, max: 3 },
  { key: "type", attr: 0x152, min: 0, max: 39 },
  { key: "close_away_value", attr: 0x153, min: 0, max: 1 },
] as const;
