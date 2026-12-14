"""Standalone HTML report of the spectra and votes computed by desk_replay.audit."""

from math import log10

from tests.bench.desk_replay import BPM


def receiver_reason(rx):
    """Show overlapping vetoes. Fit angle is a diagnostic double-precision refit."""
    if rx["vote"]:
        return "vote"
    reasons = []
    if rx["abrupt"] > 8:
        reasons.append("steps")
    elif not rx["usable"]:
        reasons.append("stage/energy")
    if not rx["evidence"]:
        fit = rx["fit"]
        if min(fit["half_amplitudes"]) <= 0.25:
            reasons.append("amplitude")
        if fit["power_ratio"] <= 8:
            reasons.append("power")
        angle = rx["strongest"]["phase_difference_degrees"]
        if angle is None or angle >= 60:
            reasons.append("phase")
        if not any(r in reasons for r in ("amplitude", "power", "phase")):
            reasons.append("C fit")
    if rx["harmonic"]:
        reasons.append("harmonic")
    return ", ".join(reasons)


def decision(row):
    # The compiled kernel has already decided whether the cluster won.
    if not row["stage"]:
        return "no qualifier"
    if row["confidence"] == 100:
        return "confident"
    if row["confidence"] == 50:
        return "activity / stability" if row["activity"] else "stability"
    count = sum(r["vote"] for r in row["receivers"])
    return ("no votes", "one vote")[count] if count < 2 else "no unique agreement"


def spectrum(rx):
    """Plot all 79 estimator bins, with a separate peak reference for each RX."""
    powers = rx["power_bins_24_to_102"]
    top = max(powers)
    if top <= 0:
        return "zero spectrum"
    points = []
    for i, power in enumerate(powers):
        db = 10 * log10(max(power / top, 1e-4))
        points.append(f"{i * 5},{5 - 2 * db:.1f}")
    ticks = "".join(
        f'<path d="M{x:.1f} 5v80"/><text x="{x:.1f}" y="102">{rate}</text>'
        for rate in range(50, 171, 20)
        for x in [(rate / BPM - 24) * 5]
    )
    return (
        f'<svg viewBox="-12 0 415 110" role="img" aria-label="RX{rx["rx"]} cardiac spectrum">'
        f'{ticks}<polyline points="{" ".join(points)}"/></svg>'
    )


def window(row, first):
    title = f"Frame {row['frame']} · {(row['frame'] - first) * 0.07:.2f} s · bin {row['center']}"
    votes = " · ".join(
        f"{r['strongest']['bpm']:.1f}{'✓' if r['vote'] else ''}"
        for r in row["receivers"]
    )
    yield f"<details><summary>{title}<b>{decision(row)}</b><span>{votes}</span></summary>"
    yield (
        "<table><tr><th>RX<th>Peak<br>bpm<th>Power<br>dB<th>Min half<br>rad<th>Phase<br>degrees"
        "<th>Steps<th>Receiver decision<th>Spectrum · bpm</tr>"
    )
    for rx in row["receivers"]:
        fit = rx["fit"]
        ratio = fit["power_ratio"]
        db = f"{10 * log10(ratio):.2f}" if ratio > 0 else "—"
        phase = rx["strongest"]["phase_difference_degrees"]
        angle = f"{phase:.1f}" if phase is not None else "—"
        yield (
            f"<tr><td>{rx['rx']}<td>{rx['strongest']['bpm']:.2f}<td>{db}"
            f"<td>{min(fit['half_amplitudes']):.3f}<td>{angle}<td>{rx['abrupt']}"
            f"<td>{receiver_reason(rx)}<td>{spectrum(rx)}</tr>"
        )
    yield "</table></details>"


def render(result):
    body = [
        """<!doctype html><html lang="en"><meta charset="utf-8">
<title>Sleep · pulse evidence</title><style>
body{font:16px/1.5 system-ui;color:#172c40;margin:3vw auto;width:min(95%,1150px)}
p{max-width:85ch} summary{padding:9px;cursor:pointer} b{margin-left:2em;color:#006964}
span{float:right} details{border-top:1px solid #d5dfe6;font-variant-numeric:tabular-nums;overflow:auto}
details[open]{background:#eef6fa} table{width:100%;text-align:left} td,th{padding:6px}
svg{width:100%;min-width:245px} path{stroke:#bccad1} text{font-size:13px;text-anchor:middle}
polyline{stroke:#006964;stroke-width:2;fill:none} @media(max-width:850px){span,b{display:block;float:none;margin:0}}
</style><h1>Sleep · pulse evidence</h1>
<p>Expand a row for all four receivers. Times mark the last sample relative to the first saved frame.
Each 21 s window shares 284 samples with the next. Gaps follow a change of range or incomplete history.
The four peaks are RX0–3 in bpm. ✓ marks a receiver vote.</p>
<p>The C estimator removes a fitted respiratory fundamental. Receiver gates require at most eight
abrupt steps, power above 9.03 dB relative to local noise, both half-fits above 0.25 rad,
phase difference below 60° and no respiratory harmonic match. The displayed phase angle
is a separate numerical fit. The C flags determine the votes.</p>
<p>Two receivers must agree within 3 bpm without a distant tie. Confidence needs three consistent
updates and clear activity. Plots show FFT bins 24–102, from 0 to −40 dB relative to each receiver’s
own peak. A peak alone does not identify a pulse.</p>"""
    ]
    first = result["cardiac"]["first_frame"]
    for label, rows in [
        ("Tracker TX1 only · diagnostic", result["tracker"]),
        (
            "Selected five-bin range · chronological replay",
            result["cardiac"]["updates"],
        ),
    ]:
        if rows:
            body.append(f"<h2>{label} · {len(rows)} windows</h2>")
            for row in rows:
                body.extend(window(row, first))
    return "\n".join(body + ["</html>"])
