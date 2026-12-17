import type { PanelState } from "./types.ts";

export const MOTION_TTL_MS = 500;
export const POSITION_TTL_MS = 5000;

// Keep stationary markers between reports. A direction needs a recent velocity.
export function liveTargets(state: Pick<PanelState, "deviceFresh" | "room" | "targets">, now: number) {
  const { deviceFresh, room, targets } = state;
  const age = targets ? now - targets.receivedAt : Infinity;
  const live = deviceFresh && room === "on" && age >= 0 && age < POSITION_TTL_MS ? targets : null;
  return { live, motion: age < MOTION_TTL_MS ? live : null };
}
