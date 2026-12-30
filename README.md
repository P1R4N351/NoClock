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
- **Measured indoor bench benchmarks (SenseCAP Watcher, ESP32-S3, 8 MB Octal PSRAM, Band 2 / n25 `PCI 156`, `PLMN 302-720`):**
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
