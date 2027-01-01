#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Generate 4-panel publication-grade NoClock v1.2.0 Cellular TWTT figure (SVG + PNG)."""
from __future__ import annotations

import json
import math
import pathlib
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

TA_RTT_NS = 1_000_000.0 / 1920.0
SLOPE_CYC = 1.0 / 125.0


def norm_cdf(x: np.ndarray) -> np.ndarray:
    vec = np.vectorize(lambda z: 0.5 * math.erfc(-float(z) / math.sqrt(2.0)))
    return vec(x)


def main() -> int:
    data_path = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else "data/noclock_v1.2.0_watcher_twtt.json")
    d = json.loads(data_path.read_text(encoding="utf-8"))
    rep = d["twtt_report"]
    pre = d["pre_dwell"]
    post = d["post_dwell"]
    br = d["bridge"]
    tr1 = d.get("pre_trace") or []
    tr3 = d.get("post_trace") or []
    probes = d["vernier"]["probes"]

    plt.rcParams.update({
        "figure.facecolor": "#0b1120",
        "axes.facecolor": "#0f172a",
        "axes.edgecolor": "#334155",
        "axes.labelcolor": "#cbd5e1",
        "xtick.color": "#94a3b8",
        "ytick.color": "#94a3b8",
        "text.color": "#e2e8f0",
        "grid.color": "#334155",
    })
    fig, axes = plt.subplots(2, 2, figsize=(13.6, 8.8), dpi=160)
    fig.suptitle(
        f"NoClock v1.2.0 — Live Cellular TWTT & Active RF-PA Perturbation (1937.5 MHz, PCI 156, SenseCAP Watcher)",
        fontsize=12.2, fontweight="bold", color="#f8fafc", y=0.98,
    )

    # Panel A: Continuous y_rf & die temp across Phase 1 -> Phase 2 bridge -> Phase 3
    axa = axes[0, 0]
    t1 = np.array([r[0] / 10.0 for r in tr1], dtype=float)
    y1 = np.array([r[2] / 10.0 if r[2] is not None else np.nan for r in tr1], dtype=float)
    c1 = np.array([r[3] / 10.0 if r[3] > -400 else np.nan for r in tr1], dtype=float)
    t_off = float(br["bridge_s"])
    t3 = np.array([t_off + r[0] / 10.0 for r in tr3], dtype=float)
    y3 = np.array([r[2] / 10.0 if r[2] is not None else np.nan for r in tr3], dtype=float)
    c3 = np.array([r[3] / 10.0 if r[3] > -400 else np.nan for r in tr3], dtype=float)
    t_p1_end = float(t1[-1]) if len(t1) else 30.0
    axa.axvspan(t_p1_end, t_off, color="#fb7185", alpha=0.14, label="Phase 2: +12 dBm PRACH TX")
    l1, = axa.plot(t1, y1, color="#38bdf8", lw=2.0, marker="o", ms=3.0, label="y_RF (ppb)")
    axa.plot(t3, y3, color="#38bdf8", lw=2.0, marker="o", ms=3.0)
    if np.isfinite(br.get("y_bridge_ppb", np.nan)):
        l_br = axa.hlines(br["y_bridge_ppb"], t_p1_end, t_off, colors="#34d399", linestyles="--", lw=1.8,
                          label=f"Bridge y={br['y_bridge_ppb']:.1f} ppb")
    else:
        l_br = None
    axat = axa.twinx()
    l2, = axat.plot(np.concatenate([t1, t3]), np.concatenate([c1, c3]),
                    color="#fb923c", lw=1.4, ls="-.", marker="s", ms=2.5, label="Die temp (°C)")
    axa.set_xlabel("Elapsed time (s)")
    axa.set_ylabel("Fractional frequency (ppb)", color="#38bdf8")
    axat.set_ylabel("ESP32-S3 die temp (°C)", color="#fb923c")
    axa.set_title("A. Pre-TX → Active PRACH → Post-TX Clock Trajectory", fontsize=10.0, fontweight="bold")
    axa.grid(True, alpha=0.22)
    handles = [l1, l2] + ([l_br] if l_br is not None else [])
    axa.legend(handles=handles, fontsize=7.4, loc="lower left", frameon=True, facecolor="#0f172a", edgecolor="#334155")

    # Panel B: Sub-Quantum Vernier CDF fit
    axb = axes[0, 1]
    hits = [(int(r[0]), int(r[1])) for r in probes if int(r[2]) == 1]
    mu_ta = float(rep["mu_ta"])
    sig_ta = float(rep["correlator_jitter_ns"]) / TA_RTT_NS
    xs_u = np.array([ta - 0.5 - dc * SLOPE_CYC for dc, ta in hits], dtype=float)
    lo_t, hi_t = min(ta for _, ta in hits), max(ta for _, ta in hits)
    grid = np.linspace(mu_ta - 1.1, mu_ta + 1.1, 200)
    # Empirical transition points per threshold
    colors = ["#38bdf8", "#34d399", "#fbbf24", "#f472b6", "#a78bfa"]
    for idx, t in enumerate(range(lo_t + 1, hi_t + 1)):
        by_dc: dict[int, list[int]] = {}
        for dc, ta in hits:
            by_dc.setdefault(dc, []).append(1 if ta >= t else 0)
        dcs = sorted(by_dc.keys())
        pos = np.array([t - 0.5 - dc * SLOPE_CYC for dc in dcs], dtype=float)
        prob = np.array([sum(by_dc[dc]) / len(by_dc[dc]) for dc in dcs], dtype=float)
        axb.scatter(pos, prob, s=26, color=colors[idx % len(colors)], alpha=0.9, label=f"TA ≥ {t}")
    axb.plot(grid, norm_cdf((mu_ta - grid) / sig_ta), color="#f8fafc", lw=2.0,
             label=f"MLE τ_prop={rep['prop_delay_ns']:.1f}±{rep['prop_delay_se_ns']:.1f} ns")
    axb.axvline(mu_ta, color="#34d399", ls=":", lw=1.4)
    axb.set_xlabel("Dither-corrected threshold (TA units)")
    axb.set_ylabel("P(RAR TA ≥ T)")
    axb.set_ylim(-0.06, 1.08)
    axb.set_title(f"B. Sub-Quantum TWTT Vernier ({len(hits)}/{len(probes)} hits, {rep['ta_superres_x']:.1f}×)",
                  fontsize=10.0, fontweight="bold")
    axb.grid(True, alpha=0.22)
    axb.legend(fontsize=7.3, loc="best", frameon=True, facecolor="#0f172a", edgecolor="#334155")

    # Panel C: Pre-TX vs Post-TX overlapping ADEV / HDEV / TDEV
    axc = axes[1, 0]
    for src, label_p, c_a, c_h in [
        (pre["taus"], "Pre-TX", "#38bdf8", "#34d399"),
        (post["taus"], "Post-TX", "#f472b6", "#fbbf24"),
    ]:
        tau = np.array([p["tau_s"] for p in src if p.get("adev") is not None], dtype=float)
        adev = np.array([p["adev"] for p in src if p.get("adev") is not None], dtype=float)
        tau_h = np.array([p["tau_s"] for p in src if p.get("hdev") is not None], dtype=float)
        hdev = np.array([p["hdev"] for p in src if p.get("hdev") is not None], dtype=float)
        if len(tau):
            axc.loglog(tau, adev, marker="o", lw=1.9, color=c_a, label=f"{label_p} ADEV")
        if len(tau_h):
            axc.loglog(tau_h, hdev, marker="s", lw=1.6, ls="--", color=c_h, label=f"{label_p} HDEV")
    axc.set_xlabel("Averaging time τ (s)")
    axc.set_ylabel("Fractional stability σ(τ)")
    axc.set_title("C. Overlapping ADEV & HDEV: Pre-TX vs Post-TX", fontsize=10.0, fontweight="bold")
    axc.grid(True, which="both", alpha=0.20)
    axc.legend(fontsize=7.3, loc="best", frameon=True, facecolor="#0f172a", edgecolor="#334155")

    # Panel D: Epoch error budget comparison (log scale, ns)
    axd = axes[1, 1]
    labels = ["Passive\n(uncorr. prop.)", "Integer TA\n(±½ quantum)", "TWTT stat.\n(prop_SE ⊕ TDEV)", "Post-TX\nTDEV floor"]
    vals = [
        max(float(rep["prop_delay_ns"]), 1.0),
        0.5 * 0.5 * TA_RTT_NS,  # half one-way TA quantum (~130.2 ns)
        max(float(rep["epoch_unc_stat_ns"]), 0.5),
        max(float(rep["tdev_min_post_ns"]), 0.5),
    ]
    bar_c = ["#fb7185", "#fbbf24", "#34d399", "#38bdf8"]
    xb = np.arange(len(labels))
    bars = axd.bar(xb, vals, width=0.58, color=bar_c)
    axd.set_yscale("log")
    axd.set_ylim(0.5, max(vals) * 4.5)
    for b, v in zip(bars, vals):
        axd.text(b.get_x() + b.get_width() / 2.0, v * 1.25, f"{v:.1f} ns",
                 ha="center", va="bottom", fontsize=8.0, color="#f8fafc", fontweight="bold")
    axd.set_xticks(xb, labels, fontsize=8.0)
    axd.set_ylabel("Timing error / uncertainty (ns, log)")
    axd.set_title("D. Epoch Bias & Statistical Uncertainty Budget (ex. δ_HW)", fontsize=10.0, fontweight="bold")
    axd.grid(True, axis="y", alpha=0.22)

    plt.tight_layout(rect=[0, 0.02, 1, 0.94])
    pathlib.Path("docs").mkdir(exist_ok=True)
    fig.savefig("docs/fig_noclock_twtt.svg")
    fig.savefig("docs/fig_noclock_twtt.png")
    plt.close(fig)
    print("WROTE docs/fig_noclock_twtt.{svg,png}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
