import { liveTargets, POSITION_TTL_MS } from "./live-targets.ts";
import { html, nothing } from "lit";
import { decodeTargetMetadata, targetToGrid } from "./protocol.ts";
import type { PanelState } from "./types.ts";
import type { MessageValues } from "./localize.ts";

type Translate = (key: string, values?: MessageValues) => string;
export function renderTargetPanel(s: PanelState, translate: Translate, now: number) {
    const report = s.targets;
    const elapsed = report ? now - report.receivedAt : Infinity;
    const { live } = liveTargets(s, now);
    return html`<section class="section target-panel">
      <div class="row">
        <h3>${translate("Target data")}</h3>
        <span class="pill ${live ? "live" : "warning"}"
          >${live ? translate("Live report") : translate("No fresh targets")}</span
        >
      </div>
      <p class="tiny">
        ${translate("Report: {report}.", { report: report ? translate("{seconds} s ago · sequence {sequence}", { seconds: Math.max(0, Math.floor(elapsed / 1000)), sequence: report.sequence }) : translate("not received yet") })}
      </p>
      ${
        live
          ? html`<div class="target-cards">
                ${live.items.map((t) => {
                  let m;
                  try {
                    m = decodeTargetMetadata(t.raw_hex);
                  } catch {
                    return html`<p>
                      ${translate("T{id}: invalid record", { id: t.slot })}
                    </p>`;
                  }
                  const p = targetToGrid(t);
                  const fields = [
                    [translate("X · cm"), t.x_cm],
                    [translate("Y · cm"), t.y_cm],
                    [translate("Vx · cm/s"), m.vx_cm_s],
                    [translate("Vy · cm/s"), m.vy_cm_s],
                    [translate("Speed · cm/s"), m.speed_cm_s],
                    [translate("SNR · code"), m.snr_raw],
                    [translate("Status"), m.status],
                    [
                      translate("Posture"),
                      m.posture === "sitting"
                        ? translate("Sitting")
                        : m.posture === "standing"
                          ? translate("Standing")
                          : m.posture === "none"
                            ? translate("No value")
                            : translate("Code {code}", { code: m.posture_code }),
                    ],
                    [
                      translate("Radar zone"),
                      m.zone === 0 ? translate("0 · no match") : m.zone,
                    ],
                  ];
                  return html`<article class="target-card">
                    <div class="row">
                      <strong>T${t.slot}</strong
                      ><span class="pill"
                        >c${p.column.toFixed(2)} · r${p.row.toFixed(2)}</span
                      >
                    </div>
                    <dl>
                      ${fields.map(
                        ([label, value]) =>
                          html`<div>
                            <dt>${label}</dt>
                            <dd>${value}</dd>
                          </div>`,
                      )}
                    </dl>
                    <details>
                      <summary>${translate("Record · 14 bytes")}</summary>
                      <code>${t.raw_hex}</code>
                    </details>
                  </article>`;
                })}
              </div>
              ${report!.items.length === 0 ? html`<p>${translate("The device reported no targets.")}</p>` : nothing}`
          : html`<p>
              ${!report ? translate("Waiting for an actual radar report.") : !s.deviceFresh ? translate("Sensor unavailable or data stale.") : s.room === "off" ? translate("Room clear.") : elapsed >= POSITION_TTL_MS ? translate("The last report is stale.") : translate("Waiting for fresh targets.")}
              ${translate("Values hidden.")}
            </p>`
      }
      <p class="tiny">
        ${translate("The radar reuses slots 0–9. X runs across the sensor face and Y measures distance from it. Vx and Vy show velocity along each axis. The arrow projects one second of travel. SNR is a raw tracker value. With posture reports off, all targets appear standing. Zone shows the first match on the radar.")}
      </p>
    </section>`;
}
