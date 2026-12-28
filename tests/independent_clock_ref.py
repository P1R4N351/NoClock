#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Independent Python/NumPy cross-validation suite for NoClock.
Zero shared C synthesizer or estimator code."""
import argparse
import json
import math
import subprocess
import tempfile
from pathlib import Path
import numpy as np


def np_gold(c_init: int, n_bits: int) -> np.ndarray:
    x1 = np.zeros(31 + 1600 + n_bits, dtype=np.uint8)
    x2 = np.zeros(31 + 1600 + n_bits, dtype=np.uint8)
    x1[0] = 1
    for i in range(31):
        x2[i] = (c_init >> i) & 1
    for n in range(1600 + n_bits):
        x1[n + 31] = x1[n + 3] ^ x1[n]
        x2[n + 31] = x2[n + 3] ^ x2[n + 2] ^ x2[n + 1] ^ x2[n]
    return x1[1600:1600 + n_bits] ^ x2[1600:1600 + n_bits]


def np_stability(x_s: np.ndarray, valid: np.ndarray, t0_s: float, m: int):
    n = len(x_s)
    tau = m * t0_s
    # ADEV
    sa, na = 0.0, 0
    for i in range(n - 2 * m):
        if valid[i] and valid[i + m] and valid[i + 2 * m]:
            d2 = x_s[i + 2 * m] - 2.0 * x_s[i + m] + x_s[i]
            sa += d2 * d2
            na += 1
    # HDEV
    sh, nh = 0.0, 0
    for i in range(n - 3 * m):
        if valid[i] and valid[i + m] and valid[i + 2 * m] and valid[i + 3 * m]:
            d3 = x_s[i + 3 * m] - 3.0 * x_s[i + 2 * m] + 3.0 * x_s[i + m] - x_s[i]
            sh += d3 * d3
            nh += 1
    # MDEV / TDEV
    req = (4 * m + 4) // 5
    sm, nm = 0.0, 0
    for i in range(n - 3 * m + 1):
        inn, nv = 0.0, 0
        for j in range(m):
            k = i + j
            if valid[k] and valid[k + m] and valid[k + 2 * m]:
                inn += x_s[k + 2 * m] - 2.0 * x_s[k + m] + x_s[k]
                nv += 1
        if nv >= req and nv > 0:
            mu = inn / nv
            sm += mu * mu
            nm += 1
    adev = math.sqrt(sa / (2.0 * tau * tau * na)) if na >= 2 else 0.0
    hdev = math.sqrt(sh / (6.0 * tau * tau * nh)) if nh >= 2 else 0.0
    mdev = math.sqrt(sm / (2.0 * tau * tau * nm)) if nm >= 2 else 0.0
    tdev_ns = (tau / math.sqrt(3.0)) * mdev * 1e9 if nm >= 2 else 0.0
    return adev, hdev, mdev, tdev_ns, na, nh, nm


def run_metro(bin_path: str, tmpdir: Path, x_s: np.ndarray, valid: np.ndarray,
              t0_s: float, y_rf=None, rf_valid=None):
    p = tmpdir / "series.txt"
    with p.open("w") as f:
        for k in range(len(x_s)):
            rv = int(rf_valid[k]) if rf_valid is not None else 0
            yr = float(y_rf[k]) if y_rf is not None else 0.0
            f.write(f"{k} {int(valid[k])} {x_s[k]:.16e} {rv} {yr:.9f}\n")
    out = subprocess.check_output([bin_path, "--metro", str(p), str(t0_s)], text=True)
    return json.loads(out)


def test_stability_models(bin_path: str, tmpdir: Path):
    rng = np.random.default_rng(42)
    n, t0 = 600, 0.05
    t = np.arange(n) * t0
    valid = np.ones(n, dtype=np.uint8)

    # 1a. Pure quadratic phase x(t) = 0.5 * D * t^2 (D = +20 ppb/s)
    drift = 20.0e-9
    x_quad = 0.5 * drift * t * t
    r = run_metro(bin_path, tmpdir, x_quad, valid, t0)
    assert r["ok"], r
    for tp in r["taus"]:
        tau = tp["tau_s"]
        expected_adev = abs(drift) * tau / math.sqrt(2.0)
        rel_err = abs(tp["adev"] - expected_adev) / expected_adev
        assert rel_err < 1e-9, (tp, expected_adev, rel_err)
        if tp["nh"] >= 2:
            assert tp["hdev"] < 1e-18, ("HDEV not drift-immune", tp)
        else:
            assert tp["hdev"] is None, tp

    # 1b. White PM, White FM, Random Walk FM, White PM + Drift, and 5% dropouts
    wpm = rng.normal(0.0, 10.0e-9, size=n)
    wfm = np.cumsum(rng.normal(0.0, 50.0e-9 * math.sqrt(t0), size=n))
    rwfm = np.cumsum(np.cumsum(rng.normal(0.0, 20.0e-9 * math.sqrt(t0), size=n)) * t0)
    wpm_drift = wpm + 0.5 * 30.0e-9 * t * t
    v_gap = np.ones(n, dtype=np.uint8)
    drop_idx = rng.choice(n, size=int(0.05 * n), replace=False)
    v_gap[drop_idx] = 0

    for label, x_arr, v_arr in [
        ("WPM", wpm, valid),
        ("WFM", wfm, valid),
        ("RWFM", rwfm, valid),
        ("WPM+Drift", wpm_drift, valid),
        ("WPM+Drift+5%Gap", wpm_drift, v_gap),
    ]:
        res = run_metro(bin_path, tmpdir, x_arr, v_arr, t0)
        assert res["ok"], (label, res)
        for tp in res["taus"]:
            ra, rh, rm, rt, na, nh, nm = np_stability(x_arr, v_arr, t0, tp["m"])
            assert tp["na"] == na and tp["nh"] == nh and tp["nm"] == nm
            if nm < 2:
                assert tp["mdev"] is None and tp["tdev_ns"] is None, (label, tp)
            if nh < 2:
                assert tp["hdev"] is None, (label, tp)
            if na >= 2 and ra > 0:
                assert abs(tp["adev"] - ra) / ra < 1e-9, (label, tp, ra)
            if nh >= 2 and rh > 0:
                assert abs(tp["hdev"] - rh) / rh < 1e-9, (label, tp, rh)
            if nm >= 2 and rm > 0:
                assert abs(tp["mdev"] - rm) / rm < 1e-9, (label, tp, rm)
                assert abs(tp["tdev_ns"] - rt) / rt < 1e-6, (label, tp, rt)
        if label == "WPM":
            m0 = res["taus"][0]["mdev"]
            m_mid = res["taus"][4]["mdev"]  # m=16
            slope = math.log10(m_mid / m0) / math.log10(16.0)
            assert -1.7 < slope < -1.3, ("WPM MDEV slope", slope)
        if label == "WPM+Drift":
            tp_hi = next(tp for tp in reversed(res["taus"]) if tp["hdev"] is not None)
            assert tp_hi["hdev"] < 0.1 * tp_hi["adev"], ("HDEV should suppress drift", tp_hi)
    # Gap accuracy check vs gapless
    r_full = run_metro(bin_path, tmpdir, wpm_drift, valid, t0)
    r_gap = run_metro(bin_path, tmpdir, wpm_drift, v_gap, t0)
    assert r_gap["mdev_method"] == "masked_80pct", r_gap
    assert any(tp["nm_partial"] > 0 for tp in r_gap["taus"]), r_gap
    assert all(tp["nm_partial"] == 0 for tp in r_full["taus"]), r_full
    assert r_gap["n_rf_valid"] == 0 and r_gap["y_rf_ppb"] is None, r_gap
    for a, b in zip(r_full["taus"][:6], r_gap["taus"][:6]):
        assert abs(a["adev"] - b["adev"]) / a["adev"] < 0.15, (a, b)
        assert abs(a["hdev"] - b["hdev"]) / a["hdev"] < 0.15, (a, b)
    print("PASS test_stability_models (quadratic, WPM, WFM, RWFM, WPM+Drift, 5% gaps)")


def synth_lte_sf_40m(pci: int, nprb: int, sf: int, sym0_40m: float, cfo_hz: float,
                     snr_db: float, rng: np.random.Generator) -> np.ndarray:
    """Independently synthesize a 40 MS/s 3GPP TS 36.211 LTE subframe."""
    fs30 = 30.72e6
    fs40 = 40.0e6
    n_samp = 46080
    nfft = 2048
    n_sc = 12 * nprb
    half = 6 * nprb
    starts = [160, 2352, 4544, 6736, 8928, 11120, 13312,
              15520, 17712, 19904, 22096, 24288, 26480, 28672]
    cp_len = [160, 144, 144, 144, 144, 144, 144,
              160, 144, 144, 144, 144, 144, 144]
    # Build continuous 30.72 MS/s subframe
    t_30 = np.zeros(30720, dtype=np.complex128)
    for l in range(14):
        spec = np.zeros(nfft, dtype=np.complex128)
        # Random QPSK PDSCH across band
        bits = rng.integers(0, 2, size=(n_sc, 2))
        qpsk = ((1 - 2 * bits[:, 0]) + 1j * (1 - 2 * bits[:, 1])) / math.sqrt(2.0)
        for k in range(n_sc):
            b = (nfft - half + k) if k < half else (1 + k - half)
            spec[b] = qpsk[k]
        # Overwrite Port-0 CRS on l=0, 4, 7, 11
        if l in (0, 4, 7, 11):
            ns = 2 * sf + (l // 7)
            ls = l % 7
            c_init = 1024 * (7 * (ns + 1) + ls + 1) * (2 * pci + 1) + (2 * pci + 1)
            c = np_gold(c_init, 2 * 220)
            skip = 2 * (110 - nprb)
            v = (0 if ls == 0 else 3)
            shift = (v + (pci % 6)) % 6
            for m in range(2 * nprb):
                rr = (1.0 - 2.0 * c[skip + 2 * m]) / math.sqrt(2.0)
                ri = (1.0 - 2.0 * c[skip + 2 * m + 1]) / math.sqrt(2.0)
                k = 6 * m + shift
                b = (nfft - half + k) if k < half else (1 + k - half)
                spec[b] = rr + 1j * ri
        sym = np.fft.ifft(spec) * math.sqrt(nfft)
        cp = sym[-cp_len[l]:]
        s0 = starts[l] - cp_len[l]
        t_30[s0:s0 + cp_len[l]] = cp
        t_30[starts[l]:starts[l] + nfft] = sym

    # Exact bandlimited resample onto 40 MS/s using exact FFT shift? Use sinc interp
    # Evaluate t_30 at u = (n - sym0_40m) * (fs30 / fs40) via 16-tap Blackman-sinc
    n_idx = np.arange(n_samp, dtype=np.float64)
    u = (n_idx - sym0_40m) * (fs30 / fs40)
    out = np.zeros(n_samp, dtype=np.complex128)
    valid_mask = (u >= 8.0) & (u < 30720.0 - 9.0)
    uv = u[valid_mask]
    iv = np.floor(uv).astype(np.int64)
    fv = uv - iv
    acc = np.zeros(len(uv), dtype=np.complex128)
    for tap in range(-7, 9):
        d = fv - tap
        # Windowed sinc
        w = 0.42 + 0.5 * np.cos(np.pi * d / 8.0) + 0.08 * np.cos(2.0 * np.pi * d / 8.0)
        acc += t_30[iv + tap] * np.sinc(d) * w
    out[valid_mask] = acc
    # Apply CFO
    out *= np.exp(1j * 2.0 * np.pi * cfo_hz * n_idx / fs40)
    # Add AWGN
    sig_pwr = np.mean(np.abs(out[valid_mask]) ** 2)
    noise_std = math.sqrt(sig_pwr * (10.0 ** (-snr_db / 10.0)) / 2.0)
    out += noise_std * (rng.standard_normal(n_samp) + 1j * rng.standard_normal(n_samp))
    # Quantize to int16 (scale to ~120 RMS)
    scale = 120.0 / math.sqrt(sig_pwr)
    iq = np.empty(2 * n_samp, dtype=np.int16)
    iq[0::2] = np.clip(np.round(out.real * scale), -32000, 32000).astype(np.int16)
    iq[1::2] = np.clip(np.round(out.imag * scale), -32000, 32000).astype(np.int16)
    return iq


def test_lte_obs(bin_path: str, tmpdir: Path):
    rng = np.random.default_rng(123)
    cases = [
        (2000.00, +3.7, 20.0),
        (2000.37, -412.5, 20.0),
        (1998.16, +628.0, 20.0),
        (2005.22, -18.4, 20.0),
    ]
    for sym0_true, cfo_true, snr_db in cases:
        iq = synth_lte_sf_40m(156, 100, 0, sym0_true, cfo_true, snr_db, rng)
        p = tmpdir / "iq40.bin"
        iq.tofile(p)
        init_cfo = 0.0 if abs(cfo_true) < 50.0 else (cfo_true - 120.0)
        out = subprocess.check_output(
            [bin_path, "--obs", str(p), "156", "100", "4", "0", "2000.0", str(init_cfo)],
            text=True,
        )
        r = json.loads(out)
        assert r["ok"], (sym0_true, cfo_true, r)
        terr_samp = abs(r["sym0_pos_40m"] - sym0_true)
        terr_ns = terr_samp * 25.0
        ferr_hz = abs(r["cfo_hz"] - cfo_true)
        assert terr_samp < 0.12, (sym0_true, r["sym0_pos_40m"], terr_ns)
        assert ferr_hz < 3.0, (cfo_true, r["cfo_hz"], ferr_hz)
        print(f"  obs true=({sym0_true:.2f}, {cfo_true:+.1f}Hz) err=({terr_ns:.2f}ns, {ferr_hz:.2f}Hz) sinr={r['rs_sinr_db']:.1f}dB")

    # 10-frame ramp at -3000 ppb clock error (receiver slow by -3 ppm => arrivals move later or earlier)
    # Using receiver offset y_rx = -3000 ppb => f_lo = f_c*(1+y_rx) => cfo_meas = -f_c*y_rx
    f_c = 2.12e9
    y_rx = -3000.0e-9
    cfo_ramp = -f_c * y_rx
    sym0s, cfos = [], []
    # 5 frames apart: 50 ms nominal; arrival offset in true time is 0, in rx clock is -dt_true * y_rx
    t_frames = np.arange(10) * 0.05
    for k, tf in enumerate(t_frames):
        # True signal arrives at 2000.0 + (-y_rx * tf * 40e6) in rx samples (wait: if rx runs slow by y_rx<0,
        # fewer rx ticks elapse per true second, so arrival moves EARLIER in rx samples!)
        sym0_k = 2000.0 + (y_rx * tf) * 40.0e6
        iq = synth_lte_sf_40m(156, 100, 0, sym0_k, cfo_ramp, 24.0, rng)
        p = tmpdir / "iq_ramp.bin"
        iq.tofile(p)
        out = subprocess.check_output(
            [bin_path, "--obs", str(p), "156", "100", "4", "0", "2000.0", str(cfo_ramp)],
            text=True,
        )
        r = json.loads(out)
        assert r["ok"], r
        sym0s.append((r["sym0_pos_40m"] - 2000.0) / 40.0e6)
        cfos.append(r["cfo_hz"])
    slope_ppb = np.polyfit(t_frames, sym0s, 1)[0] * 1e9
    y_rf_ppb = -(np.mean(cfos) * 1e9 / f_c)
    assert abs(slope_ppb - (-3000.0)) < 15.0, (slope_ppb, y_rf_ppb)
    assert abs(y_rf_ppb - (-3000.0)) < 15.0, (slope_ppb, y_rf_ppb)
    assert abs(slope_ppb - y_rf_ppb) < 15.0, (slope_ppb, y_rf_ppb)
    print(f"PASS test_lte_obs (ramp y_time={slope_ppb:.2f} ppb, y_rf={y_rf_ppb:.2f} ppb)")

    # Continuous CFO-drift tracking past +1000 Hz Nyquist (+300 Hz -> +1800 Hz in 150 Hz steps)
    cfo_track = 300.0
    for cfo_true in range(300, 1801, 150):
        iq = synth_lte_sf_40m(156, 100, 0, 2000.25, float(cfo_true), 22.0, rng)
        p = tmpdir / "iq_cfo_trk.bin"
        iq.tofile(p)
        out = subprocess.check_output(
            [bin_path, "--obs", str(p), "156", "100", "4", "0", "2000.0", str(cfo_track)],
            text=True,
        )
        r = json.loads(out)
        assert r["ok"], (cfo_true, cfo_track, r)
        assert abs(r["cfo_hz"] - cfo_true) < 3.0, (cfo_true, cfo_track, r["cfo_hz"])
        cfo_track = 0.6 * cfo_track + 0.4 * r["cfo_hz"]
    print("PASS test_cfo_drift_tracking (+300 Hz -> +1800 Hz, zero +1000 Hz wrap)")


def test_cfo_capture_boundaries(bin_path: str, tmpdir: Path):
    p = tmpdir / "cfo-boundary.iq"

    def observe(iq, seed):
        iq.tofile(p)
        args = [bin_path, "--obs", str(p), "156", "100", "4", "0", "2000.0", str(seed)]
        return json.loads(subprocess.check_output(args, text=True))

    for cfo in (-3500.0, -2050.0, -1050.0, -1000.0, -950.0, 950.0, 1000.0, 1050.0, 2050.0, 3500.0):
        iq = synth_lte_sf_40m(156, 100, 0, 2000.37, cfo, 28, np.random.default_rng(456))
        result = observe(iq, 0.0)
        assert result["ok"] and result["rf_valid"], (cfo, result)
        assert abs(result["cfo_hz"] - cfo) < 3, (cfo, result)
        assert abs(result["sym0_pos_40m"] - 2000.37) < 0.12, (cfo, result)

    # Impose an inconsistent CP phase without moving or changing the pilot-bearing FFT windows.
    iq = synth_lte_sf_40m(156, 100, 0, 2000.37, 120, 28, np.random.default_rng(456)).reshape(-1, 2)
    for start, length in ((208, 208), (3063, 188), (5917, 188), (8771, 188)):
        prefix = iq[2000 + start - length:2000 + start]
        rotated = (prefix[:, 0] + 1j * prefix[:, 1]) * np.exp(0.28j)
        prefix[:] = np.round(np.column_stack((rotated.real, rotated.imag)))
    result = observe(iq, 0.0)
    assert result["ok"] and not result["rf_valid"] and result["cfo_hz"] is None, result
    assert abs(result["sym0_pos_40m"] - 2000.37) < 0.12, result
    print("PASS test_cfo_capture_boundaries (both signs, stale seed, timing-only on ambiguous RF)")


def test_kalman_holdover(bin_path: str, tmpdir: Path):
    rng = np.random.default_rng(7)
    n, t0 = 1200, 0.05
    t = np.arange(n) * t0
    y0 = -3000.0e-9
    drift = 15.0e-9  # +15 ppb/s
    x_true = y0 * t + 0.5 * drift * t * t
    x_obs = x_true + rng.normal(0.0, 10.0e-9, size=n)
    y_true_ppb = (y0 + drift * t) * 1e9
    y_rf_obs = y_true_ppb + rng.normal(0.0, 5.0, size=n)
    valid = np.ones(n, dtype=np.uint8)
    r = run_metro(bin_path, tmpdir, x_obs, valid, t0, y_rf=y_rf_obs, rf_valid=valid)
    kf = r["kf"]
    assert kf["ok"], kf
    assert abs(kf["raw_end_ns"]) > 140000.0, kf
    assert kf["innov_rms_ns"] < 20.0, kf
    assert abs(kf["drift_ppb_s"] - 15.0) < 2.0, kf
    assert abs(kf["rf_kf_mean_ppb"]) < 5.0, kf
    assert abs(kf["ho_3s_end_ns"]) < 200.0, kf
    assert abs(kf["ho_3s_end_ns"]) < 0.25 * abs(kf["ho_2s_end_ns"]), kf
    print(f"PASS test_kalman_holdover (raw={kf['raw_end_ns']:.0f}ns, innov_rms={kf['innov_rms_ns']:.2f}ns, "
          f"drift={kf['drift_ppb_s']:.2f}ppb/s, ho_2s={kf['ho_2s_end_ns']:.0f}ns, ho_3s={kf['ho_3s_end_ns']:.1f}ns)")


def run_forensics(bin_path: str, tmpdir: Path, rows):
    p = tmpdir / "bands.txt"
    with p.open("w") as f:
        for row in rows:
            f.write(" ".join(str(x) for x in row) + "\n")
    out = subprocess.check_output([bin_path, "--forensics", str(p)], text=True)
    return json.loads(out)


def test_forensics(bin_path: str, tmpdir: Path):
    # ok is_nr f_khz off_hz pci nprb ports tdd corr lo_res t_mid n_ok n_tries sinr y_time y_time_se y_rf y_rf_se
    # Local XTAL drifts +20 ppb/s starting at -3000 ppb; NR has +390 ppb carrier offset (so y_rf = y_xtal - 390)
    def yx(t): return -3000.0 + 20.0 * t
    rows_a = [
        (1, 0, 2120000, 0.0, 156, 100, 4, 0, -3000, 0, 0.0, 40, 40, 20.0, yx(0.0), 1.0, yx(0.0) + 1.2, 1.0),
        (1, 0, 1937500, 0.0, 156, 75, 2, 0, -3000, 0, 5.0, 40, 40, 17.0, yx(5.0) - 0.8, 1.2, yx(5.0) + 0.5, 1.2),
        (1, 0, 2605000, 0.0, 156, 100, 4, 1, -3000, 0, 10.0, 40, 40, 21.0, yx(10.0) + 1.1, 0.9, yx(10.0) - 0.4, 0.9),
        (1, 0, 2650000, 0.0, 156, 100, 4, 0, -3000, 0, 15.0, 40, 40, 19.0, yx(15.0) - 0.5, 1.1, yx(15.0) + 0.9, 1.1),
        (1, 0, 2120000, 0.0, 156, 100, 4, 0, -3000, 0, 20.0, 40, 40, 20.0, yx(20.0), 1.0, yx(20.0) - 0.7, 1.0),
        (1, 1, 2120000, 450000.0, 156, 0, 0, 0, -3000, 0, 22.0, 8, 10, 10.0, 0.0, 0.0, yx(22.0) - 390.0, 3.0),
    ]
    ra = run_forensics(bin_path, tmpdir, rows_a)
    assert ra["ok"] and ra["max_lte_frame_err_ppb"] < 5.0, ra
    for b in ra["bands"][:5]:
        assert b["verdict"] == "RELATIVE_COHERENT", b
    nr = ra["bands"][5]
    assert nr["reference"] == "extrapolated", nr
    assert nr["y_time_ppb"] is None and nr["d_frame_ppb"] is None, nr
    assert nr["verdict"] == "RF_CARRIER_OFFSET" and abs(nr["d_rf_ppb"] - 390.0) < 2.0, nr

    # Test B: rogue +150 ppb frame clock on 2605.0 MHz
    rows_b = list(rows_a[:5])
    r2 = list(rows_b[2])
    r2[14] = yx(10.0) - 150.0  # y_time shifted => delta_frame = +150 ppb
    rows_b[2] = tuple(r2)
    rb = run_forensics(bin_path, tmpdir, rows_b)
    assert rb["bands"][2]["verdict"] == "FRAME_CLOCK_OFFSET", rb["bands"][2]
    for idx in (0, 1, 3, 4):
        assert rb["bands"][idx]["verdict"] == "RELATIVE_COHERENT", rb["bands"][idx]
    # Missing, different-PCI, and nonchronological A2 cannot establish a bracket.
    bad_pci = list(rows_a[4])
    bad_pci[4] += 1
    bad_time = list(rows_a[4])
    bad_time[10] = -1.0
    for rows in (rows_a[:4], rows_a[:4] + [bad_pci], rows_a[:4] + [bad_time]):
        result = run_forensics(bin_path, tmpdir, rows)
        assert not result["ok"] and result["a2"] == -1, result
        assert result["anchor_drift_ppb_s"] is None and result["max_lte_frame_err_ppb"] is None, result
        for band in result["bands"]:
            assert band["ok"] and band["verdict"] == "UNBRACKETED", band
            assert band["reference"] == "unavailable" and band["d_rf_ppb"] is None, band
    # NaN and infinity are serialized as null.
    bad_numeric = list(rows_a[5])
    bad_numeric[3] = float("inf")
    bad_numeric[13] = float("nan")
    numeric_res = run_forensics(bin_path, tmpdir, rows_a[:5] + [bad_numeric])
    last = numeric_res["bands"][-1]
    assert last["off_hz"] is None and last["sinr_db"] is None, last
    print("PASS test_forensics (4/4 locked LTE + NR +390ppb + rogue +150ppb frame clock)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", default="./noclock_verify")
    args = ap.parse_args()
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        test_stability_models(args.bin, tmp)
        test_lte_obs(args.bin, tmp)
        test_cfo_capture_boundaries(args.bin, tmp)
        test_kalman_holdover(args.bin, tmp)
        test_forensics(args.bin, tmp)
    print(f"ALL INDEPENDENT CHECKS PASSED for {args.bin}")


if __name__ == "__main__":
    main()
