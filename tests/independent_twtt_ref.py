#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Independent Python/math Bernoulli probit MLE cross-check for NoClock v1.2.0 TWTT."""
from __future__ import annotations

import argparse
import json
import math
import pathlib
import subprocess

TA_RTT_NS = 1_000_000.0 / 1920.0
SLOPE_CYC = 1.0 / 125.0


def norm_cdf(z: float) -> float:
    return 0.5 * math.erfc(-z / math.sqrt(2.0))


def norm_pdf(z: float) -> float:
    return math.exp(-0.5 * z * z) / math.sqrt(2.0 * math.pi)


def py_probit_fit(probes: list[tuple[int, int, int]]) -> tuple[float, float, float]:
    hits = [(dc, ta) for dc, ta, h in probes if h]
    lo, hi = min(ta for _, ta in hits), max(ta for _, ta in hits)
    thresh = list(range(lo + 1, hi + 1))
    b0 = sum(ta for _, ta in hits) / len(hits)
    b1 = 1.0
    for _ in range(50):
        g0 = g1 = h00 = h01 = h11 = 0.0
        for dc, ta in hits:
            for t in thresh:
                y = 1.0 if ta >= t else 0.0
                j1 = -(t - 0.5) + SLOPE_CYC * dc
                eta = b0 + b1 * j1
                p = min(max(norm_cdf(eta), 1e-12), 1.0 - 1e-12)
                phi = norm_pdf(eta)
                w = (phi * phi) / (p * (1.0 - p))
                r = (y - p) * phi / (p * (1.0 - p))
                g0 += r
                g1 += r * j1
                h00 += w
                h01 += w * j1
                h11 += w * j1 * j1
        h00 += 1e-9
        h11 += 1e-9
        det = h00 * h11 - h01 * h01
        d0 = (h11 * g0 - h01 * g1) / det
        d1 = (-h01 * g0 + h00 * g1) / det
        b0 += d0
        b1 = min(max(b1 + d1, 0.05), 40.0)
        if abs(d0) + abs(d1) < 1e-10:
            break
    mu_ta = b0 / b1
    prop_ns = 0.5 * mu_ta * TA_RTT_NS
    jitter_ns = (1.0 / b1) * TA_RTT_NS
    return mu_ta, prop_ns, jitter_ns


def run_cli(binary: str, probes: list[tuple[int, int, int]]) -> dict:
    csv = "dither_cyc,ta,hit\n" + "\n".join(f"{dc},{ta},{h}" for dc, ta, h in probes) + "\n"
    p = subprocess.run([binary], input=csv, text=True, capture_output=True, check=True)
    return json.loads(p.stdout)


def check_pair(label: str, binary: str, probes: list[tuple[int, int, int]]) -> None:
    c = run_cli(binary, probes)
    mu, prop, jit = py_probit_fit(probes)
    dm = abs(c["mu_ta"] - mu)
    dp = abs(c["prop_delay_ns"] - prop)
    dj = abs(c["correlator_jitter_ns"] - jit)
    assert dm < 1e-4 and dp < 1e-2 and dj < 1e-2 and c["prop_delay_ns"] > 0.0, f"{label} mismatch: dm={dm} dp={dp} dj={dj} prop={c['prop_delay_ns']}"
    print(f"  {label}: mu_ta={c['mu_ta']:.5f} prop_ns={c['prop_delay_ns']:.3f}±{c['prop_delay_se_ns']:.3f} jit={c['correlator_jitter_ns']:.3f} (dm={dm:.2e})")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True)
    args = ap.parse_args()
    # Deterministic synthetic dataset spanning TA=22..25
    synth: list[tuple[int, int, int]] = []
    mu_true, sig_true = 23.42, 0.24
    for dc in range(-120, 121, 15):
        for off in (-0.30, -0.10, 0.10, 0.30):
            val = mu_true + dc * SLOPE_CYC + off * sig_true
            synth.append((dc, int(round(val)), 1))
    check_pair("SYNTH", args.bin, synth)
    live = pathlib.Path("data/noclock_v1.2.0_watcher_twtt.json")
    if live.exists():
        d = json.loads(live.read_text(encoding="utf-8"))
        probes = [(int(r[0]), int(r[1]), int(r[2])) for r in d["vernier"]["probes"]]
        check_pair("LIVE_SEQ100", args.bin, probes)
    print(f"independent_twtt_ref PASS ({args.bin})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
