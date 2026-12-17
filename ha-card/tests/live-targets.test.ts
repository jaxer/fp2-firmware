import test from "node:test";
import assert from "node:assert/strict";
import { liveTargets } from "../src/live-targets.ts";

test("motion expires before position, and neither survives vacancy or stale telemetry", () => {
  const targets = {
    receivedAt: 1000, sequence: 1, count: 1, approaching: [3], leaving: [],
    items: [{ slot: 1, x_cm: 100, y_cm: 400, status: 0, raw_hex: "0100640190ff6a004b0000000202" }],
  };
  const state = { deviceFresh: true, room: "on", targets } as const;
  const empty = { live: null, motion: null };
  assert.deepEqual(liveTargets(state, 999), empty);
  assert.deepEqual(liveTargets(state, 1499), { live: targets, motion: targets });
  assert.deepEqual(liveTargets(state, 1500), { live: targets, motion: null });
  assert.deepEqual(liveTargets(state, 6000), empty);
  assert.deepEqual(liveTargets({ ...state, targets: null }, 1000), empty);
  assert.deepEqual(liveTargets({ ...state, room: "off" }, 1000), empty);
  assert.deepEqual(liveTargets({ ...state, deviceFresh: false }, 1000), empty);
});
