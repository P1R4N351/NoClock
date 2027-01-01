/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* NoClock: Receive-only ESP32-S3 Cellular Clock Measurement,
 * Overlapping ADEV/HDEV/MDEV/TDEV Metrology & Multi-Band Clock Forensics.
 * Zero heap in src/, 0 B static .data/.bss, zero PII. */
#ifndef NOCLOCK_H
#define NOCLOCK_H

#include "nodss.h"

#ifdef __cplusplus
extern "C" {
#endif

#define NOCLOCK_RX_ONLY   1
#define NOCLOCK_VERSION   "1.2.0"
#define NOCLOCK_MAX_PTS   1200
#define NOCLOCK_MAX_TAUS  10
#define NOCLOCK_MAX_BANDS 8
#define NOCLOCK_CIR_NFFT  2048

typedef enum {
	NOCLOCK_VERDICT_INVALID            = 0,
	NOCLOCK_VERDICT_RELATIVE_COHERENT    = 1,
	NOCLOCK_VERDICT_RF_CARRIER_OFFSET  = 2,
	NOCLOCK_VERDICT_FRAME_CLOCK_OFFSET = 3,
	NOCLOCK_VERDICT_UNBRACKETED = 4
} noclock_verdict_t;

typedef struct {
	bool   ok;
	bool   rf_valid;
	int    sf;
	int    nprb;
	double sym0_pos_40m;
	float  cfo_hz;
	float  rs_sinr_db;
	float  crs_coh;
	float  cir_peak_ratio;
} noclock_lte_obs_t;

typedef struct {
	int    m;
	double tau_s;
	double adev;
	double hdev;
	double mdev;
	double tdev_ns;
	int    n_adev;
	int    n_hdev;
	int    n_mdev;
	int    n_mdev_partial;
} noclock_tau_pt_t;

typedef struct {
	bool   ok;
	int    n_used;
	double raw_wander_peak_ns;
	double raw_wander_end_ns;
	double innov_rms_ns;
	double innov_p95_ns;
	double y_start_ppb;
	double y_end_ppb;
	double drift_ppb_per_s;
	double drift_first_half_ppb_per_s;
	double drift_second_half_ppb_per_s;
	double rf_vs_kf_mean_ppb;
	double rf_vs_kf_rms_ppb;
	int    n_rf_cmp;
	double holdover_dur_s;
	double holdover_raw_end_ns;
	double holdover_2state_end_ns;
	double holdover_2state_rms_ns;
	double holdover_3state_end_ns;
	double holdover_3state_rms_ns;
} noclock_kf_res_t;

typedef struct {
	bool             ok;
	uint32_t         carrier_khz;
	int              pci;
	int              nprb;
	int              ports;
	bool             tdd;
	int32_t          corr_ppb;
	int32_t          lo_res_hz;
	double           t0_step_s;
	int              n_slots;
	int              n_valid;
	int              n_rf_valid;
	float            valid_pct;
	float            mean_sinr_db;
	double           mean_y_time_ppb;
	double           mean_y_rf_ppb;
	double           delta_rf_time_ppb;
	int              n_taus;
	noclock_tau_pt_t taus[NOCLOCK_MAX_TAUS];
	noclock_kf_res_t kf;
} noclock_dwell_res_t;

typedef struct {
	bool     ok;
	bool     is_nr;
	bool     reference_extrapolated;
	uint32_t carrier_khz;
	float    nr_off_hz;
	int      pci;
	int      nprb;
	int      ports;
	bool     tdd;
	int32_t  corr_ppb;
	int32_t  lo_res_hz;
	double   t_mid_s;
	int      n_ok;
	int      n_tries;
	float    mean_sinr_db;
	double   y_time_ppb;
	double   y_time_se_ppb;
	double   y_rf_ppb;
	double   y_rf_se_ppb;
	double   delta_self_ppb;
	double   delta_frame_vs_anchor_ppb;
	double   delta_rf_vs_anchor_ppb;
	uint8_t  verdict;
} noclock_band_t;

typedef struct {
	bool           ok;
	int            anchor_a1_idx;
	int            anchor_a2_idx;
	double         anchor_drift_ppb_per_s;
	double         anchor_span_s;
	double         max_lte_frame_err_ppb;
	double         max_lte_self_err_ppb;
	int            n_bands;
	noclock_band_t bands[NOCLOCK_MAX_BANDS];
} noclock_forensics_t;

typedef struct {
	bool       ready;
	nodss_ws_t dss_ws;
	float      cir_acc[NOCLOCK_CIR_NFFT];
	double     x_s[NOCLOCK_MAX_PTS];
	double     y_rf_ppb[NOCLOCK_MAX_PTS];
	uint8_t    valid[NOCLOCK_MAX_PTS];
	uint8_t    rf_valid[NOCLOCK_MAX_PTS];
} noclock_ws_t;

void   noclock_ws_init(noclock_ws_t *ws);
int    noclock_lte_obs_40m(noclock_ws_t *ws, const int16_t *iq40, int n_samp,
			   const novsa_cell_t *cell, int sf, double lead_40m,
			   noclock_lte_obs_t *out);
double noclock_y_rf_ppb(uint32_t carrier_khz, double offset_hz,
			int32_t corr_ppb, int32_t lo_res_hz, double cfo_hz);
int    noclock_metro_compute(const double *x_s, const uint8_t *valid,
			     const double *y_rf_ppb, const uint8_t *rf_valid,
			     int n_slots, double t0_s, noclock_dwell_res_t *res);
bool   noclock_nr_record_attempt(noclock_band_t *band, int mib_pci);
void   noclock_forensics_finalize(noclock_forensics_t *f);
int    noclock_format_dwell_json(const noclock_dwell_res_t *r, char *buf, int max_len);
int    noclock_format_forensics_json(const noclock_forensics_t *f, char *buf, int max_len);

#ifdef __cplusplus
}
#endif

#endif /* NOCLOCK_H */
