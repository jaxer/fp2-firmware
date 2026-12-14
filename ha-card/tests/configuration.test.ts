import test from "node:test";
import assert from "node:assert/strict";
import { decodeReadAll, parseConfiguration } from "../src/configuration.ts";

test("strict RAM replies keep raw/wire values and acquire the clock only on success", () => {
  let calls=0;
  const now=()=>{calls++;return 123;};
  const scalar={kind:"scalar",attribute:0x106,raw:2,wire:1,source:"radar_ram",observed_ms:0};
  assert.deepEqual(parseConfiguration(JSON.stringify(scalar),now),{...scalar,fresh:false,seenAt:123});
  for(const value of [null,{}, {...scalar,wire:2},{...scalar,observed_ms:-1},{...scalar,source:"cache"}])
    assert.equal(parseConfiguration(JSON.stringify(value),now),undefined);
  assert.equal(parseConfiguration("invalid json",now),undefined);
  assert.equal(calls,1);
});
test("map and zone replies require valid masks and typed fields", () => {
  const zone={kind:"zone",id:1,active_raw:1,sensitivity:1,type:0,close_away_raw:0,mask:"00".repeat(40),source:"radar_ram",observed_ms:42};
  assert.equal(parseConfiguration(JSON.stringify(zone),()=>0)?.kind,"zone");
  assert.equal(parseConfiguration(JSON.stringify({...zone,id:31}),()=>0),undefined);
  assert.equal(parseConfiguration(JSON.stringify({...zone,mask:"zz".repeat(40)}),()=>0),undefined);
  const map={kind:"map",attribute:0x110,mask:zone.mask,source:"radar_ram",observed_ms:42};
  assert.equal(parseConfiguration(JSON.stringify(map),()=>0)?.kind,"map");
  assert.equal(parseConfiguration(JSON.stringify({...map,attribute:0xffff}),()=>0),undefined);
});
test("whole-configuration read-back decodes every zone, scalar and mask", () => {
  const bytes = new Uint8Array(30 * 44 + 30 + 16 + 120);
  bytes.set([1, 2, 7, 0], 2 * 44); // zone 3: active, sensitivity 2, type 7, close-away enabled
  bytes[2 * 44 + 4] = 0x80;
  bytes[30 * 44 + 2] = 2; // zone 3 occupied (not part of the card's configuration)
  const scalars = 30 * 44 + 30;
  bytes[scalars + 3] = 2; // privacy expansion raw 2 → wire 1
  bytes[scalars + 7] = 3; // detection sensitivity
  bytes[scalars + 16 + 40 + 1] = 0xff; // timeout mask
  const hex = Array.from(bytes, (b) => b.toString(16).padStart(2, "0")).join("");
  const items = decodeReadAll(hex, 42, () => 1)!;
  const zone = items.find((x) => x.kind === "zone" && x.id === 3) as any;
  assert.equal(zone.active_raw, 1);
  assert.equal(zone.sensitivity, 2);
  assert.equal(zone.type, 7);
  assert.equal(zone.close_away_raw, 0);
  assert.equal(zone.mask, "80" + "00".repeat(39));
  assert.equal(items.filter((x) => x.kind === "zone").length, 30);
  const expansion = items.find((x) => x.kind === "scalar" && x.attribute === 0x106) as any;
  assert.equal(expansion.raw, 2);
  assert.equal(expansion.wire, 1);
  const timeout = items.find((x) => x.kind === "map" && x.attribute === 0x109) as any;
  assert.equal(timeout.mask, "00ff" + "00".repeat(38));
  assert.equal(decodeReadAll(hex.slice(2), 42, () => 1), undefined);
  assert.equal(decodeReadAll("zz" + hex.slice(2), 42, () => 1), undefined);
});
