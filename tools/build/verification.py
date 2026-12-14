"""A deterministic simulator regression gate; quality changes require review."""

import json
from pathlib import Path
import math

BASELINE = Path(__file__).resolve().parents[2] / "sim/baseline.json"


def sim_gate(result, baseline=None):
    baseline = json.loads(BASELINE.read_text()) if baseline is None else baseline
    failures = []
    for key in ("seed", "effects", "waveform", "sensitivity", "truncated"):
        if result.get(key) != baseline.get(key):
            failures.append("incomparable " + key)
    if result.get("truncated"):
        failures.append("truncated runs cannot pass the regression gate")
    if set(result["scores"]) != set(baseline["scores"]):
        failures.append("scenario sets differ")
    for scenario, metrics in baseline["scores"].items():
        for key, old in metrics.items():
            value = result["scores"].get(scenario, {}).get(key)
            if old is None or value is None:
                if old != value:
                    failures.append(scenario + "." + key + " availability changed")
            elif not math.isclose(value, old, rel_tol=0, abs_tol=1e-6):
                failures.append(f"{scenario}.{key}: {value} != {old}")
    if result["scores"].get("empty", {}).get("false_points_per_frame") != 0:
        failures.append("empty room has false points")
    if failures:
        raise ValueError("sim regression gate failed: " + "; ".join(failures))
    print(
        "PASS simulator regression gate: all scenarios/metrics match the reviewed fixed-seed baseline (1e-6 absolute tolerance)"
    )
