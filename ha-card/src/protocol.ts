import { translate, type Language } from "./localize.ts";
import type { Posture, RadarTarget } from "./types.ts";
export const SPECIAL_MAPS = [
  {
    attribute: 0x107,
    label: "Boundaries / exclusions",
    description: "Affects coordinate retention and target output.",
  },
  {
    attribute: 0x109,
    label: "Entrances/exits",
    description: "Affects zone state and nearby targets.",
  },
  {
    attribute: 0x110,
    label: "Interference sources",
    description: "May exclude matching targets from the tracker.",
  },
];
// Value names follow the community FP2 protocol notes (hansihe, esphome_fp2_ng); undocumented values are not offered.
export const SCALAR_CONTROLS = [
  {
    attribute: 0x106,
    label: "Proximity · 0106",
    min: 0,
    max: 2,
    advanced: true,
    options: [
      { value: 0, label: "Far" },
      { value: 1, label: "Medium" },
      { value: 2, label: "Close" },
    ],
  },
  {
    attribute: 0x111,
    label: "Sensitivity · 0111",
    min: 0,
    max: 3,
    advanced: true,
    options: [
      { value: 1, label: "Low" },
      { value: 2, label: "Medium" },
      { value: 3, label: "High" },
    ],
  },
  {
    attribute: 0x122,
    label: "Coordinate rotation · 0122",
    min: 0,
    max: 2,
    advanced: true,
    options: [
      { value: 0, label: "Consistent" },
      { value: 1, label: "Opposite" },
      { value: 2, label: "Automatic" },
    ],
  },
  {
    attribute: 0x170,
    label: "Installation angle · 0170",
    min: 0,
    max: 3,
    advanced: true,
    options: [
      { value: 1, label: "Wall" },
      { value: 2, label: "Left corner" },
      { value: 3, label: "Right corner" },
    ],
  },
];
// Installation angle 0170: 1 wall (sensor at top centre), 2 left corner, 3 right corner.
export function sensorColumn(angle?: number): number {
  return angle === 2 ? 0 : angle === 3 ? 16 : 8;
}
// Zone types from the Aqara app's own list (its tag IDs in ZONE_TYPE_CODES),
// via esphome_fp2_ng. Category rows 0, 1, 8, 12, … stay code-only. The radar
// acts only on 39, Bed: at zone sensitivity 3 a person who walked in is kept
// however long they give no points. Every other type behaves as no type.
export const ZONE_TYPE_NAMES: Record<number, string> = {
  2: "Television",
  3: "Sofa",
  4: "Fitness",
  5: "Entertainment",
  6: "Reading",
  7: "Storage",
  9: "Cloth drying",
  10: "Green plant",
  11: "Leisure",
  13: "Dressing table",
  14: "Closet",
  15: "Desk",
  16: "Deck chair",
  17: "Wardrobe",
  19: "Dining table",
  20: "Refrigerator",
  21: "Wine cabinet",
  23: "Shower",
  24: "Bathtub",
  25: "Toilet",
  27: "Wash basin",
  28: "Cooking",
  30: "Conference table",
  31: "Negotiation",
  33: "Office cubicle",
  34: "Rest",
  36: "Stairs",
  37: "Corridor",
  38: "Intersection",
  39: "Bed",
};
export const ZONE_TYPE_CODES = [
  "0",
  "1",
  "1.1",
  "1.2",
  "1.3",
  "1.4",
  "1.5",
  "1.6",
  "2",
  "2.1",
  "2.2",
  "2.3",
  "3",
  "3.1",
  "3.2",
  "3.3",
  "3.4",
  "3.5",
  "4",
  "4.1",
  "4.2",
  "4.3",
  "5",
  "5.1",
  "5.2",
  "5.3",
  "6",
  "6.1",
  "6.2",
  "7",
  "7.1",
  "7.2",
  "8",
  "8.1",
  "8.2",
  "9",
  "9.1",
  "9.2",
  "9.3",
  "3.6",
];
export function decodeMask(mask: string, language: Language = "en"): boolean[] {
  if (!/^[0-9a-f]{80}$/i.test(mask))
    throw new Error(translate("Expected 40-byte mask", language));
  return Array.from(
    { length: 320 },
    (_, i) =>
      !!(
        parseInt(mask.slice((i >> 3) * 2, (i >> 3) * 2 + 2), 16) &
        (128 >> (i % 8))
      ),
  );
}
export function encodeMask(
  bits: readonly boolean[],
  language: Language = "en",
): string {
  if (bits.length !== 320)
    throw new Error(translate("Expected 320 cells", language));
  return Array.from({ length: 40 }, (_, b) =>
    bits
      .slice(b * 8, b * 8 + 8)
      .reduce((n, v, i) => n + (v ? 128 >> i : 0), 0)
      .toString(16)
      .padStart(2, "0"),
  ).join("");
}
/** Forecast events use decimal zone IDs, 1 through 30, or "none". */
export function decodeZoneList(value: unknown): number[] {
  if (typeof value !== "string" || value === "none") return [];
  const ids = value.split(",");
  return ids.every((id) => /^(?:[1-9]|[12]\d|30)$/.test(id)) ? ids.map(Number) : [];
}

export function targetToGrid(
  target: Pick<RadarTarget, "x_cm" | "y_cm">,
) {
  return {
    column: (400 - target.x_cm) / 50,
    row: target.y_cm / 50,
  };
}
export function paintRectangle(
  mask: string,
  start: { column: number; row: number },
  end: { column: number; row: number },
  value: boolean,
): string {
  const bits = decodeMask(mask);
  for (
    let r = Math.max(0, Math.min(start.row, end.row));
    r <= Math.min(19, Math.max(start.row, end.row));
    r++
  )
    for (
      let c = Math.max(0, Math.min(start.column, end.column));
      c <= Math.min(15, Math.max(start.column, end.column));
      c++
    )
      bits[r * 16 + c] = value;
  return encodeMask(bits);
}
const signed = (n: number) => (n > 32767 ? n - 65536 : n);

export function decodeTargets(
  payload: string,
  language: Language = "en",
): RadarTarget[] {
  if (!/^[0-9a-f]+$/i.test(payload) || payload.length % 2)
    throw new Error(translate("Malformed target payload", language));
  const bytes = Uint8Array.from(payload.match(/../g)!, (h) => parseInt(h, 16));
  if (
    bytes.length < 6 ||
    bytes.length > 2048 ||
    bytes[0] !== 1 ||
    bytes[1] !== 0x17 ||
    bytes[2] !== 6 ||
    ((bytes[3] << 8) | bytes[4]) !== bytes.length - 5 ||
    bytes.length !== 6 + bytes[5] * 14
  )
    throw new Error(translate("Malformed target report", language));
  return Array.from({ length: bytes[5] }, (_, i) => {
    const p = 6 + i * 14;
    return {
      slot: bytes[p],
      x_cm: signed(bytes[p + 1] * 256 + bytes[p + 2]),
      y_cm: signed(bytes[p + 3] * 256 + bytes[p + 4]),
      status: bytes[p + 11],
      raw_hex: payload.slice(p * 2, (p + 14) * 2),
    };
  });
}

/** 0117 byte 12: 1 sitting, 2 standing (also the start value), 255 none. */
export function postureName(code: number): Posture | null {
  return code === 1
    ? "sitting"
    : code === 2
      ? "standing"
      : code === 255
        ? "none"
        : null;
}

/** The remaining 0117 record fields. */
export function decodeTargetMetadata(
  rawHex: string,
  language: Language = "en",
) {
  if (typeof rawHex !== "string" || !/^[0-9a-f]{28}$/i.test(rawHex))
    throw new Error(translate("Expected 14-byte target record", language));
  const b = Uint8Array.from(rawHex.match(/../g)!, (h) => parseInt(h, 16));
  const u16 = (offset: number) => (b[offset] << 8) | b[offset + 1];
  const vx_cm_s = signed(u16(5)), vy_cm_s = signed(u16(7));
  return {
    vx_cm_s,
    vy_cm_s,
    speed_cm_s: Math.floor(Math.hypot(vx_cm_s, vy_cm_s)),
    snr_raw: u16(9),
    status: b[11],
    posture_code: b[12],
    posture: postureName(b[12]),
    zone: b[13],
  };
}
