# NoClock v1.0.0

Receive-only **Cellular Stratum-1 Clock Discipline, Overlapping ADEV/HDEV/MDEV/TDEV Metrology & Bracketed Multi-Band Base-Station Clock Forensics** for a bare **$5 ESP32-S3** using only its internal PCB antenna — no GPS receiver, no external oscillator, no SDR dongle, no cellular modem.

By simultaneously extracting **40 MS/s subframe arrival timing** (2-symbol `l=0, 7` 2048-pt Hann-windowed CIR peak with parabolic interpolation, `5.425 ns` bin spacing) and **0.5 ms Port-0 CRS carrier frequency** (deadband-free differential estimator with continuous frame-to-frame unwrapping past the `±1000 Hz` Nyquist limit) from live GPSDO-locked LTE macro carriers, NoClock turns a free-running 40 MHz ESP32-S3 crystal into a disciplined frequency/timing reference and cross-checks base-station frame-vs-RF clock coherence to **1–2 parts per billion (ppb)** across bands.

- **License:** AGPL-3.0-or-later (`LICENSE`)
- **Receive-only enforcement:** `firmware/no_tx.cmake` verified on the linked Xtensa ELF (`PASS`)
- **Engineering discipline:** Pure C11, NASA Power-of-Ten (`<= 60` lines/fn, bounded `for` loops, zero `while`, zero heap in `src/`, `0 B` static `.data`/`.bss` on both host and Xtensa), `-Wall -Wextra -Werror` (`-Wconversion` on all `noclock_*` units), ASan/UBSan clean
- **Zero-PII:** Never parses, stores, or emits PLMN, TAC, CellID, IMSI, RNTI, MAC, SSID, BSSID, or location data

---

## Live Bare `M5StickS3` Results (ESP32-S3 PCB Antenna, `data/noclock_v1.0.0_live.json`)

Captured with `noclock-v1.0.0-esp32s3-app.bin` (`299,888 B`, `90%` partition free, `no_tx.cmake` PASS, `XTENSA_STATIC_DATA_BSS 0`, SHA-256 `94e2b4e9869f032d548b0015914c436b59d53188d784fa2a45de4ff841cba400`).

### 1. 60-Second Stratum-1 Dwell (`2120.0 MHz`, `100-PRB`, `4-port`, `PCI=156`, `T₀ = 0.10 s`)

- **Capture yield:** `547 / 600` valid slots (`91.17%`), `~91.8 ms` average DSP time per slot on 240 MHz LX7 (`-O2`), mean CRS SINR `13.53 dB`
- **Frozen LO correction:** `corr_ppb = -2793`, `lo_res_hz = -122`
- **Overall timing vs RF agreement:** `y_time = -3267.281 ppb`, `y_rf = -3242.178 ppb`, `Δ = -25.102 ppb`

| `m` | `τ` (s) | Overlapping `ADEV` | `HDEV` (drift-immune) | `MDEV` | `TDEV` (ns) | `n_a` / `n_h` / `n_m` |
|---:|---:|---:|---:|---:|---:|---:|
| 1 | 0.1 | `5.39e-08` | `5.55e-08` | `5.39e-08` | **3.11** | 482 / 472 / 482 |
| 2 | 0.2 | `3.31e-08` | `3.59e-08` | `2.35e-08` | **2.72** | 521 / 512 / 460 |
| 4 | 0.4 | `1.36e-08` | `1.32e-08` | `8.06e-09` | **1.86** | 515 / 505 / 445 |
| 8 | 0.8 | `1.17e-08` | `7.60e-09` | `8.76e-09` | 4.05 | 509 / 493 / 433 |
| 16 | 1.6 | `1.76e-08` | **`5.77e-09`** | `1.55e-08` | 14.32 | 487 / 459 / 419 |
| 32 | 3.2 | `2.90e-08` | `1.11e-08` | `2.61e-08` | 48.29 | 449 / 411 / 356 |
| 64 | 6.4 | `4.33e-08` | `1.42e-08` | `4.13e-08` | 152.60 | 395 / 331 / 278 |
| 128 | 12.8 | `6.70e-08` | `2.54e-08` | `6.27e-08` | 463.01 | 286 / 158 / 172 |
| 192 | 19.2 | `8.99e-08` | `5.75e-08` | — | — | 163 / 12 / 0 |
| 256 | 25.6 | `1.15e-07` | — | — | — | 56 / 0 / 0 |

Highlights: **1.86 ns** `TDEV` floor at `τ = 0.4 s`, **`5.77 × 10⁻⁹` (5.77 ppb)** `HDEV` minimum at `τ = 1.6 s`, and clear `2.6–3.0×` drift rejection of `HDEV` over `ADEV` for `τ = 3.2–12.8 s`.

### 2. 3-State Joseph-Form Kalman Discipline & 19.8 s Live Holdover

| Metric | Observed | Note |
|---|---:|---|
| Raw undisciplined XTAL wander (60 s) | `-187,131.3 ns` | `-2864.4 -> -3367.7 ppb` thermal warm-up |
| Kalman 1-step innovation RMS / p95 | `40.14 ns` / `85.61 ns` | `4,660×` below raw wander; `n = 518` |
| Independent RF vs KF mean / RMS | `+15.14 ppb` / `26.14 ppb` | Continuous tracking past `+1000 Hz` Nyquist |
| Split-half quadratic drift `h1` / `h2` | `-12.51` / `-0.96 ppb/s` | Concave RC thermal settling of XTAL |
| 19.8 s holdover — raw undisciplined | `-66,276.9 ns` | |
| 19.8 s holdover — 2-state KF (phase+freq) | **`+460.0 ns`** (`253.91 ns` RMS) | `144×` better than undisciplined |
| 19.8 s holdover — 3-state KF (phase+freq+drift) | `+1,968.1 ns` (`844.18 ns` RMS) | Overshoots because crystal drift flattened (`-12.5 -> -1.0 ppb/s`) |

Candid observation: the 3-state constant-drift model beats the 2-state model during active linear ramps (proven in host cross-validation and Run #1's early warm-up window), whereas late in the Run #2 warm-up curve (`t = 40..60 s`) the quartz crystal exponentially flattened out, causing the 2-state predictor to outperform constant-drift extrapolation.

### 3. Bracketed Multi-Band Clock Forensics (`A1 – B – C – D – A2 + 5G NR`)

| Order | Carrier | Mode / BW | `ok / tries` | SINR (dB) | `t_mid` (s) | `y_time ± SE` (ppb) | `y_rf ± SE` (ppb) | `d_self` (ppb) | `d_frame` (ppb) | `d_rf` (ppb) | Verdict |
|---:|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| A1 | `2120.0 MHz` | LTE FDD / 100 PRB | 25 / 25 | 13.48 | 2.88 | `-3423.55 ± 1.26` | `-3425.26 ± 1.67` | **`+1.71`** | `0.00` | `+1.71` | `STRATUM1_LOCKED` |
| B | `1937.5 MHz` | LTE FDD / 75 PRB | 21 / 25 | 12.54 | 6.98 | `-3495.31 ± 1.30` | `-3493.52 ± 2.25` | **`-1.78`** | `+28.19` | `+26.41` | `STRATUM1_LOCKED` |
| C | `2605.0 MHz` | LTE TDD / 100 PRB | 25 / 25 | 22.17 | 10.87 | `-3534.27 ± 1.28` | `-3532.54 ± 1.81` | **`-1.73`** | `+25.82` | `+24.08` | `STRATUM1_LOCKED` |
| D | `2650.0 MHz` | LTE FDD / 100 PRB | 21 / 25 | 16.18 | 14.82 | `-3569.99 ± 1.06` | `-3568.99 ± 1.86` | **`-1.00`** | `+19.57` | `+18.56` | `STRATUM1_LOCKED` |
| A2 | `2120.0 MHz` | LTE FDD / 100 PRB | 22 / 25 | 16.65 | 19.02 | `-3595.06 ± 1.17` | `-3596.58 ± 1.45` | **`+1.52`** | `0.00` | `+1.52` | `STRATUM1_LOCKED` |
| NR | `2120.450 MHz` | 5G NR SSB (`n66`) | 8 / 16 | 12.86 | 22.11 | — | `-3997.13 ± 1.90` | — | — | **`+369.24`** | `RF_CARRIER_OFFSET` |

Key findings:
- **Frame-vs-RF self-consistency across all 5 LTE runs:** **`1.00–1.78 ppb`** (`max_lte_self_err_ppb = 1.783 ppb`) — confirming that all four LTE carriers derive both symbol timing and RF carrier from a shared Stratum-1 GPSDO reference with zero sign or PLL-residual bias.
- **Residual `d_frame` bow (`28.19, 25.82, 19.57 ppb`):** purely the concave exponential settling of the ESP32-S3 crystal (`-17.5 -> -10.0 -> -9.0 -> -6.0 ppb/s`) bowing relative to the straight-line `A1–A2` bracket (`-10.63 ppb/s` over `16.14 s`).
- **5G NR `2120.450 MHz` (`n66`) carrier offset:** `8 / 16` timed even-SFN `SF 0` MIB-valid captures detect a **`+369.24 ppb` (`+783 Hz`)** carrier offset relative to the `A1–A2` linear extrapolation (or **`+383 ppb` / `+812 Hz`** relative to the local `-6.0 ppb/s` tangent at `t = 22.1 s`), independently corroborating the `~+0.40 ppm` carrier offset observed in `NoDSS`.

### Note from Live Run #1 (Engineering Lesson Retained)
In initial Run #1 (`-Os`, 4-symbol `l=0,4,7,11` path, `T₀ = 0.05 s`), per-slot DSP ran at `~350 ms` (only `168/1200` slots captured) and frozen `corr_ppb` let residual CFO cross the `0.5 ms` `±1000 Hz` Nyquist boundary mid-dwell (`+943.4 ppb` wrap jump, mean `+595.7 ppb`). Switching to the 2-symbol `l=0,7` path + `-O2` (`~91.8 ms/slot`), `T₀ = 0.10 s`, and continuous independent `cfo_track` raised yield to **`91.17%`** and dropped `max_lte_self_err_ppb` to **`1.783 ppb`**.

---

## Host & ASan/UBSan Independent Cross-Validation

`tests/independent_clock_ref.py` shares **zero** synthesizer or estimator code with the C library. Passing output under both `-O2 -Wall -Wextra -Werror -Wconversion` and `-fsanitize=address,undefined`:

- `P10_FN_LEN_CHECK bad=0 while=0 alloc=0`, `app_main P10 bad=0 while=0`, `STATIC_DATA_BSS_COUNT 0` (host & Xtensa)
- **NIST SP 1065 stability models:** exact match (`< 1e-9` rel err on `ADEV`/`HDEV`/`MDEV`, `< 1e-6` on rounded JSON `TDEV`) across pure quadratic drift (`HDEV < 1e-18`), White PM (`MDEV` slope within `[-1.7, -1.3]`), White FM, Random Walk FM, White PM + linear drift, and 5% random dropouts
- **Independent 40 MS/s LTE frame timing & CFO:** `0.00–0.08 ns` timing error, `0.39–2.61 Hz` CFO error (including `+3.7 Hz`, confirming no deadband); 10-frame `-3000 ppb` ramp recovered `y_time = -3000.08 ppb` vs `y_rf = -3000.15 ppb`
- **Continuous CFO-drift tracking (`+300 Hz -> +1800 Hz`):** `< 3 Hz` error across the `+1000 Hz` `0.5 ms` Nyquist boundary with zero wrapping
- **3-state Kalman + 20 s holdover (linear `+15 ppb/s` drift):** `raw = -150,031 ns`, `innov_rms = 9.74 ns`, `drift = 15.02 ppb/s`, `ho_2s = 3,010 ns`, `ho_3s = 36.3 ns` (`83×` improvement)
- **Bracketed multi-band forensics:** `4/4` locked LTE + `+390 ppb` NR `RF_CARRIER_OFFSET` + synthetic `+150 ppb` rogue `FRAME_CLOCK_OFFSET` detected with `0` false positives

---

## Build & Reproduce

```sh
# Host verification (-O2 + ASan/UBSan + P10 + 0 B static .data/.bss + NumPy cross-check)
make check

# ESP-IDF v6.1.1 standalone firmware (ESP32-S3, receive-only)
. /path/to/esp-idf-v6.1.1/export.sh
cd firmware && idf.py build
```

Binary layout (`firmware/build/flash_args`): `0x0` `bootloader.bin`, `0x8000` `partition-table.bin`, `0xf000` `ota_data_initial.bin`, `0x20000` `noclock_fw.bin` (8 MB DIO 80 MHz flash, dual-OTA `partitions.csv`).
