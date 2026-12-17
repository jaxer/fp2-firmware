import { html, nothing, svg } from "lit";
import { decodeMask, targetToGrid, decodeTargetMetadata } from "./protocol.ts";
import type { PanelState, RadarTarget } from "./types.ts";

/** One second of constant velocity, in the same grid as the target marker. */
function motionArrow(t: RadarTarget) {
  if (t.status !== 0) return nothing;
  const { vx_cm_s, vy_cm_s, speed_cm_s } = decodeTargetMetadata(t.raw_hex);
  if (speed_cm_s < 30) return nothing;
  const start = targetToGrid(t);
  const end = targetToGrid({ x_cm: t.x_cm + vx_cm_s, y_cm: t.y_cm + vy_cm_s });
  const dx = end.column - start.column, dy = end.row - start.row;
  const angle = Math.atan2(dy, dx) * 180 / Math.PI;
  const length = Math.hypot(dx, dy);
  return svg`<g class="motion" pointer-events="none"
    transform=${`translate(${start.column} ${start.row}) rotate(${angle})`}>
    <path d=${`M0 0H${length - .18}`} stroke="white" stroke-width=".19"/>
    <path d=${`M0 0H${length - .18}`} stroke="#075985" stroke-width=".11"/>
    <path transform=${`translate(${length} 0)`} d="M0 0L-.34 -.2V.2Z"
      fill="#075985" stroke="white" stroke-width=".04" stroke-linejoin="round"/>
  </g>`;
}

export function targetMarkers(live: Snapshot, moving: boolean) {
  return live?.items.map((target) => {
    const { column, row } = targetToGrid(target);
    return svg`<g class="target" data-target-id=${target.slot}>
      ${moving ? motionArrow(target) : nothing}
      <circle cx=${column} cy=${row} r=".25" fill="#04b9c1" stroke="#fff" stroke-width=".06"/>
      <text x=${column + 0.32} y=${row + 0.12} font-size=".4" font-weight="700"
        fill="var(--primary-text-color)">T${target.slot}</text>
    </g>`;
  }) ?? nothing;
}

// Draw only the perimeter. Native occupancy keeps its per-cell outlines.
function forecastOutline(cells: boolean[], entering: boolean) {
  let path = "";
  cells.forEach((on, i) => {
    if (!on) return;
    const x = i % 16, y = Math.floor(i / 16);
    if (!cells[i - 16]) path += `M${x} ${y}h1`;
    if (!cells[i + 16]) path += `M${x} ${y + 1}h1`;
    if (!x || !cells[i - 1]) path += `M${x} ${y}v1`;
    if (x === 15 || !cells[i + 1]) path += `M${x + 1} ${y}v1`;
  });
  return svg`<g class=${entering ? "approaching" : "leaving"} pointer-events="none">
    <path d=${path} stroke="white" stroke-width=".24"/>
    <path d=${path} stroke=${entering ? "#047857" : "#b45309"}
      stroke-width=".15" stroke-dasharray=${entering ? "none" : ".27 .13"}/>
  </g>`;
}

type Snapshot = PanelState["targets"];

export function forecastOverlay(s: PanelState, f: Snapshot) {
  if (!f) return nothing;
  return [...f.leaving, ...f.approaching].map((id) => {
    const z = s.zones[id];
    return z?.active_raw ? forecastOutline(decodeMask(z.mask), f.approaching.includes(id)) : nothing;
  });
}

export function forecastSummary(s: PanelState, f: Snapshot, approach: string, leave: string) {
  const names = (ids: number[]) => ids.map((id) => s.zoneNames[id] || id).join(", ");
  return html`<div style="display:flex;gap:8px;min-height:1.6em;font-size:12px;flex-wrap:wrap">
    ${f?.approaching.length ? html`<span style="border-bottom:3px solid #059669">${approach} · ${names(f.approaching)}</span>` : nothing}
    ${f?.leaving.length ? html`<span style="border-bottom:3px dashed #d97706">${leave} · ${names(f.leaving)}</span>` : nothing}
  </div>`;
}
