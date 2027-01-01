# NoClock v1.0.1

Receive-only **Cellular Reference Clock Discipline, Overlapping ADEV/HDEV/MDEV/TDEV Metrology & Bracketed Multi-Band Clock Comparison** for a bare **$5 ESP32-S3** using only its internal PCB antenna — no GPS receiver, no external oscillator, no SDR dongle, no cellular modem.

By simultaneously extracting **40 MS/s subframe arrival timing** (2-symbol `l=0, 7` 2048-pt Hann-windowed CIR peak with parabolic interpolation, `5.425 ns` bin spacing) and **0.5 ms Port-0 CRS carrier frequency** (deadband-free differential estimator disambiguated by cyclic-prefix phase and continuous frame-to-frame tracking across the `±1000 Hz` Nyquist limit) from live LTE macro carriers, NoClock disciplines a free-running 40 MHz ESP32-S3 crystal and measures relative frame-vs-RF coherence across bands to a few parts per billion (ppb). Relative carrier/frame agreement does not by itself prove an absolute Stratum-1 or GPSDO reference.

- **License:** AGPL-3.0-or-later (`LICENSE`)
- **Receive-only enforcement:** `firmware/no_tx.cmake` verified on the linked Xtensa ELF (`PASS`)
- **Engineering discipline:** Pure C11, NASA Power-of-Ten (`<= 60` lines/fn, bounded `for` loops, zero `while`, zero heap in `src/`, `0 B` static `.data`/`.bss` on both host and Xtensa), `-Wall -Wextra -Werror` (`-Wconversion` on all `noclock_*` units), ASan/UBSan clean
- **Zero-PII:** Never parses, stores, or emits PLMN, TAC, CellID, IMSI, RNTI, MAC, SSID, BSSID, or location data

---

## What Changed in `v1.0.1` (Independent Audit Remediation)

Addressed all four findings from the independent offline audit of `v1.0.0`:
1. **Cyclic-prefix CFO ambiguity resolution + explicit RF validity:** Resolves the `2 kHz` CRS ambiguity using CP phase (verified `±950 Hz` from `0 Hz` seed and up to `±3500 Hz`), rejects ambiguous RF without corrupting valid timing, and tracks `n_rf_valid` separately from `n_valid`.
2. **Matched `A1/A2` bracket & relative-coherence terminology:** Withholds cross-band verdicts when `A2` is missing, non-chronological, or mismatched in PCI; flags `extrapolated` NR observations outside the bracket; replaces `STRATUM1_LOCKED` with `RELATIVE_COHERENT`.
3. **Masked MDEV/TDEV labeling & JSON `null` safety:** Explicitly labels `mdev_method: "masked_80pct"` with `nm_partial` counts, serializes unsupported and nonfinite values as JSON `null`, and checks output buffer truncation bounds.
4. **Actual NR attempt accounting & PCI lock check:** Records actual loop attempts rather than the configured 16-slot budget and accepts only MIB-valid NR observations matching the expected PCI.

---

## Live Bare `M5StickS3` Results (`v1.0.1`, `data/noclock_v1.0.1_live.json`)

Captured with `noclock-v1.0.1-esp32s3-app.bin` (`303,296 B`, `90%` partition free, `no_tx.cmake` PASS, `XTENSA_STATIC_DATA_BSS 0`, SHA-256 `dfd852f2def1dca9fff7fdf788615a3b826cd4a3f958fbe56287bf3ba1f1bc51`).

### 1. 60-Second Dwell (`2120.0 MHz`, `100-PRB`, `4-port`, `PCI=156`, `T₀ = 0.10 s`)

- **Capture yield:** `565 / 600` valid timing slots (`94.17%`), `530 / 600` valid RF slots, `~92.2 ms/slot` DSP runtime (`-O2`), mean CRS SINR `16.57 dB`
- **Frozen LO correction:** `corr_ppb = -3538`, `lo_res_hz = -176`
- **Timing vs RF agreement:** `y_time = -3650.92 ppb`, `y_rf = -3641.41 ppb`, `Δ = -9.51 ppb`

| `m` | `τ` (s) | Overlapping `ADEV` | `HDEV` (drift-immune) | `MDEV` (`masked_80pct`) | `TDEV` (ns) | `n_a` / `n_h` / `n_m` (`partial`) |
|---:|---:|---:|---:|---:|---:|---:|
| 1 | 0.1 | `5.84e-08` | `6.08e-08` | `5.84e-08` | **3.37** | 514 / 490 / 514 (0) |
| 2 | 0.2 | `3.10e-08` | `3.30e-08` | `2.23e-08` | **2.58** | 496 / 464 / 445 (0) |
| 4 | 0.4 | `1.48e-08` | `1.55e-08` | `7.64e-09` | **1.76** | 491 / 457 / 329 (0) |
| 8 | 0.8 | `8.38e-09` | `7.92e-09` | `4.63e-09` | 2.14 | 486 / 453 / 348 (182) |
| 16 | 1.6 | `7.96e-09` | `4.25e-09` | `7.19e-09` | 6.65 | 474 / 435 / 432 (432) |
| 32 | 3.2 | `1.28e-08` | `3.15e-09` | `1.25e-08` | 23.07 | 452 / 404 / 448 (448) |
| 64 | 6.4 | `2.37e-08` | **`3.04e-09`** | `2.34e-08` | 86.59 | 413 / 348 / 388 (388) |
| 128 | 12.8 | `4.54e-08` | `6.40e-09` | `4.37e-08` | 322.74 | 306 / 185 / 217 (217) |
| 192 | 19.2 | `6.63e-08` | `1.46e-08` | `6.56e-08` | 727.38 | 185 / 18 / 25 (25) |
| 256 | 25.6 | `8.81e-08` | `null` | `null` | `null` | 72 / 0 / 0 (0) |

Highlights: **`1.76 ns`** `TDEV` floor at `τ = 0.4 s`, **`3.04 × 10⁻⁹` (3.04 ppb)** `HDEV` minimum at `τ = 6.4 s` (`7.8×` below `ADEV`).

### 2. 3-State Joseph-Form Kalman Discipline & 19.9 s Live Holdover

| Metric | Observed | Note |
|---|---:|---|
| Raw undisciplined XTAL wander (60 s) | `-211,769.3 ns` | `-3452.7 -> -3765.4 ppb` |
| Kalman 1-step innovation RMS / p95 | **`10.90 ns` / `24.63 ns`** | `19,433×` below raw wander; `n = 538` |
| Independent RF vs KF mean / RMS | **`+2.48 ppb` / `6.40 ppb`** | `n_rf = 504` |
| Split-half quadratic drift `h1` / `h2` | `-6.63` / `-3.61 ppb/s` | Smooth thermal settling |
| 19.9 s holdover — raw undisciplined | `-74,363.8 ns` | |
| 19.9 s holdover — 2-state KF (phase+freq) | `-576.5 ns` (`269.47 ns` RMS) | `129×` better than undisciplined |
| 19.9 s holdover — 3-state KF (phase+freq+drift) | **`+431.0 ns` (`173.84 ns` RMS)** | `1.55×` lower RMS than 2-state |

### 3. Bracketed Multi-Band Clock Comparison (`A1 – B – C – D – A2 + 5G NR`)

| Order | Carrier | Mode / BW | `ok / attempts` | SINR (dB) | `t_mid` (s) | `y_time ± SE` (ppb) | `y_rf ± SE` (ppb) | `d_self` (ppb) | `d_frame` (ppb) | `ref` | Verdict |
|---:|---|---|---:|---:|---:|---:|---:|---:|---:|---|---|
| A1 | `2120.0 MHz` | LTE FDD / 100 PRB | 23 / 25 | 16.38 | 2.93 | `-3772.50 ± 1.41` | `-3776.02 ± 1.98` | `+3.53` | `0.00` | `bracketed` | `RELATIVE_COHERENT` |
| B | `1937.5 MHz` | LTE FDD / 75 PRB | 9 / 25 | `null` | `null` | `null` | `null` | `null` | `null` | `unavailable` | `INVALID` |
| C | `2605.0 MHz` | LTE TDD / 100 PRB | 22 / 25 | 21.14 | 10.96 | `-3803.92 ± 1.32` | `-3804.27 ± 1.57` | **`+0.35`** | `+11.46` | `bracketed` | `RELATIVE_COHERENT` |
| D | `2650.0 MHz` | LTE FDD / 100 PRB | 23 / 25 | 15.16 | 15.48 | `-3836.84 ± 1.00` | `-3835.95 ± 0.96` | **`-0.89`** | `+33.14` | `bracketed` | `RELATIVE_COHERENT` |
| A2 | `2120.0 MHz` | LTE FDD / 100 PRB | 21 / 25 | 14.04 | 19.96 | `-3814.84 ± 1.07` | `-3818.39 ± 0.77` | `+3.55` | `0.00` | `bracketed` | `RELATIVE_COHERENT` |
| NR | `2120.450 MHz` | 5G NR SSB (`n66`) | **8 / 8** | 14.13 | 23.04 | `null` | `-4256.85 ± 8.21` | `null` | `+434.35` (`d_rf`) | `extrapolated` | `RF_CARRIER_OFFSET` |

Historical `v1.0.0` live capture remains preserved verbatim in `data/noclock_v1.0.0_live.json` (`547/600` dwell, `1.86 ns` `TDEV`, `5.77 ppb` `HDEV`, `5/5` LTE bands `1.00–1.78 ppb` self-consistency, `+369.24 ppb` NR `n66` offset). Note that release JSON files contain aggregates rather than raw I/Q samples.

---

## Host & ASan/UBSan Independent Cross-Validation

`make check` passes under both `-O2 -Wall -Wextra -Werror -Wconversion` and `-fsanitize=address,undefined` (`P10_FN_LEN_CHECK bad=0 while=0 alloc=0`, `STATIC_DATA_BSS_COUNT 0`):
- **NIST SP 1065 stability models** (`independent_clock_ref.py`): quadratic drift (`HDEV < 1e-18`), WPM, WFM, RWFM, WPM+Drift, and 5% dropouts
- **40 MS/s LTE timing & CFO:** `0.00–0.08 ns` timing error, ramp `y_time = -3000.08` vs `y_rf = -3000.15 ppb`, `+300 -> +1800 Hz` drift tracking, and `test_cfo_capture_boundaries` (`±950 Hz` from `0 Hz` seed, stale seed, timing-only on ambiguous RF)
- **3-state Kalman + 20 s holdover:** `innov_rms = 9.74 ns`, `drift = 15.02 ppb/s`, `ho_3s = 36.3 ns` vs `ho_2s = 3,010 ns`
- **Unit & JSON safety (`tests/noclock_unit.c`):** NR actual attempt accounting, PCI matching, JSON `null` for nonfinite/unsupported values, truncation bounds, and missing/mismatched/nonchronological `A2` brackets

---

## Build & Reproduce

```sh
make check

. /path/to/esp-idf-v6.1.1/export.sh
cd firmware && idf.py build
```

Binary layout (`firmware/build/flash_args`): `0x0` `bootloader.bin`, `0x8000` `partition-table.bin`, `0xf000` `ota_data_initial.bin`, `0x20000` `noclock_fw.bin` (8 MB DIO 80 MHz flash, dual-OTA `partitions.csv`).

---

## Receive-Only (Default) vs Opt-In SoftSIM-Gated `RX/TX` Variant (`v1.1.0`)

- **Default build (`-DSDR_ENABLE_TX=OFF`):** 100% receive-only, enforced post-link by `no_tx.cmake` (`0` `esp_sdr_tx_*` / `esp_sdr_dac_*` symbols).
- **Opt-in `RX/TX` build (`-DSDR_ENABLE_TX=ON`):** Links `noclock_twoway.{h,c}` and `softsim_gate.{h,c}` (`0 B` static `.data/.bss`, zero compiled-in credentials). All TX operations **fail closed with `-EACCES`** until a valid 130-hex Onomondo/NoModem SoftSIM TLV is loaded into volatile RAM at runtime (e.g., via [`sim2softsim`](https://github.com/P1R4N351/sim2softsim) `uart_load.py`).
- **Capability:** Removes one-way propagation delay via PRACH→RAR Timing Advance (`78.070946 m/TA`, `520.83 ns` RTT), closed-loop `TA MAC CE` updates, and NVS crystal drift persistence (`Δ=±500 ppb`).
- **Measured indoor bench benchmarks (SenseCAP Watcher, ESP32-S3, 8 MB Octal PSRAM, Band 2 / n25 `PCI 156`):**
  - 4G LTE B2 (`1937.5 / 1857.5 MHz`): `rar_ta=23–24` (`1,795.6–1,873.7 m`), `0 -> -3646 -> -2460 ppb` (`49–53 °C`), `cal=-4..+9` (`lr=0`), `rar_us=14.30–14.98 ms`, `enc_us=3.07–3.22 ms`, `4/5` `ph=1, ul=1` (`snr=8.7–13.9 dB`). Honest null: `got_ip=false` (`rar_us` alone exceeds `k=1` `13.0 ms` and `k=0` `5.0 ms` budgets).
  - 5G NR n25 (`1975.450 / 1890.320 MHz`): `3/3` SIB1 (`101 B`, CRC `62c6008e`), `3/3` Octal-PSRAM PRACH TX (`gain=12, 15, 17`, `err=0`). Honest null: `rc=-116` (no NR RAR in `ra_win=10`).

```sh
# Host tests (ASan/UBSan + zero .data/.bss)
make tx_test

# Default receive-only firmware (no_tx.cmake enforced)
idf.py -C firmware -B build-rx -DIDF_TARGET=esp32s3 build

# Opt-in SoftSIM-gated RX/TX firmware
idf.py -C firmware -B build-tx -DIDF_TARGET=esp32s3 -DSDR_ENABLE_TX=ON build
```

---

## v1.2.0 — Live Cellular Two-Way Time Transfer (TWTT) & Active RF-PA Perturbation

Adds a pure C11, NASA Power-of-Ten (`<=60` lines/fn, zero `while`, zero heap, `0 B` static `.data/.bss`) **sub-quantum Bernoulli probit TWTT MLE** (`noclock_twoway_vernier_fit`, fail-closed `-EACCES` when unarmed) and **pre/post-TX dwell comparator** (`noclock_twoway_compare_dwells`), plus SenseCAP Watcher `ota_2` dual-variant builds (`SDR_BOARD=sensecap-watcher`, `SDR_ENABLE_TX=OFF|ON`).

### Live Site B 3-Phase TWTT Run (`data/noclock_v1.2.0_watcher_twtt.json`)

Captured on indoor Z-Lab `SenseCAP Watcher` (`seq=100`, `1937.5 MHz`, `PCI 156`, `75 PRB`, `2-port` FDD, bare PCB antenna, `frozen_ppb=-2251`, `p1_lo_res = p3_lo_res = -546 Hz`, `watcher_returned=true`, `cb_tripped=false`, `8,778 B` lossless SD JSON, zero Msg3/RNTI/PLMN):

| Phase | Duration / Probes | Yield / Hits | SINR (dB) | `y_time` / `y_rf` (ppb) | KF `innov_rms` | `drift` (ppb/s) | Min `TDEV` (ns) | Min `HDEV` | Die Temp (°C) |
|---|---|---:|---:|---|---:|---:|---:|---:|---:|
| 1. Pre-TX passive RX | `30.0 s` (`300` slots) | `208/300` (`69.3%`) | `12.39` | `-2429.56` / `-2424.27` | `7.26 ns` | `-4.88` | **`1.35`** | `2.11e-09` | `46.62 → 50.13` |
| 2. Active `+12 dBm` PRACH TWTT | `36.15 s` (`68` probes) | **`67/68` (`98.5%`)** | — | Bridge: **`-2473.75`** (`68.33 s`) | — | — | — | — | `50.13 → 49.69` |
| 3. Post-TX recovery RX | `30.0 s` (`300` slots) | `253/300` (`84.3%`) | `13.05` | `-2569.86` / `-2567.85` | **`4.63 ns`** | `-3.33` | **`1.11`** | **`1.61e-09`** | `49.69 → 50.57` |

- **Sub-quantum TWTT fit (`TA=22..25`, `3` transitions):** `μ_TA = 23.475 ± 0.054`, **`τ_prop = 6113.35 ± 14.09 ns`** (**`433.8×`** reduction vs passive uncorrected propagation delay), **`R = 1832.74 ± 4.22 m`** (**`18.48×`** super-resolution vs `78.07 m` TA quantum; agrees with `NoEcho v1.1.0` `1830.04 ± 3.63 m` within `0.48 σ`), correlator jitter `σ_τ = 179.53 ± 28.08 ns`, free slope ratio `1.079×` theoretical `0.008 TA/cycle`, deviance `G² = 78.47`.
- **Combined TWTT statistical epoch uncertainty (ex. fixed `δ_HW`):** **`14.14 ns`** (`hypot(14.09, 1.11)`) — **`432.5×`** below passive propagation bias (`6113.4 ns`) and **`9.2×`** below the integer-TA half-quantum (`130.2 ns`).
- **9.9 s post-TX live holdover:** raw undisciplined `-25,768.5 ns`, 2-state KF `-124.7 ns` (`53.0 ns` RMS), **3-state KF `+61.8 ns` (`32.8 ns` RMS — `417×` lower than raw)**.
- **Thermal perturbation finding:** low-duty-cycle `450 ms`-spaced PRACH bursts allowed the die to **cool by `0.44 °C`** (`50.13 → 49.69 °C`) between continuous `40 MS/s` RX DMA dwells; across the `38 s` TX window, fractional frequency shifted smoothly from `y_end = -2500.45` to `y_start = -2519.92 ppb` (`Δy_shock = -19.47 ppb`, `Δdrift = +1.54 ppb/s`) with exact `lo_res` parity (`-546 Hz`).

![NoClock v1.2.0 Live Cellular TWTT](docs/fig_noclock_twtt.png)

### Candid Scientific Disclosure

- **Uncalibrated UE hardware group delay (`δ_HW`):** One-way propagation delay derived from `RAR TA` includes any constant uncalibrated analog/digital TX+RX group delay inside the ESP32-S3 and base station. Consequently, `14.14 ns` is the **statistical epoch uncertainty** (propagation-delay SE combined in quadrature with post-TX `TDEV` floor), **not** absolute UTC accuracy without a one-time cabled `δ_HW` calibration.

### SenseCAP Watcher `v1.2.0` Dual Firmware Builds (`IDF v6.1.1`)

| Variant | Build Path | Size (B) | SHA-256 | TX Gate |
|---|---|---:|---|---|
| `RX-only` (default) | `firmware/build_rx_watcher/noclock_fw.bin` | `455,824` | `cd6ece55a7d292d71722447176eeac517fb55d9a314298475d21c40931fc4aae` | `no_tx.cmake` PASS |
| `RX/TX` (opt-in) | `firmware/build_rxtx_watcher/noclock_fw.bin` | `456,080` | `c10d82d8fc6d61040953b59ea2855ea9890a193e206c14e573a755a77914e4b9` | `softsim_gate` fail-closed |

```sh
# Host verification (-O2 + ASan/UBSan + P10 + 0 B static .data/.bss + Python cross-check)
make clean && make check && make tx_test

# SenseCAP Watcher dual builds
cd firmware && idf.py -B build_rx_watcher -DSDR_BOARD=sensecap-watcher set-target esp32s3 build
cd firmware && idf.py -B build_rxtx_watcher -DSDR_BOARD=sensecap-watcher -DSDR_ENABLE_TX=ON set-target esp32s3 build
```
