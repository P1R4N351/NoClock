/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* NoClock v1.2.0: opt-in SoftSIM-gated two-way LTE TA + sub-quantum TWTT + crystal drift. */
#ifndef NOCLOCK_TWOWAY_H_
#define NOCLOCK_TWOWAY_H_

#include <stddef.h>
#include <stdint.h>
#include "noclock.h"
#include "softsim_gate.h"

#define NOCLOCK_TWTT_MAX_PROBES 256U
#define NOCLOCK_TWTT_MAX_THRESH 16U

typedef struct {
	uint16_t rar_ta;
	uint16_t current_ta;
	uint32_t ta_cmd_count;
	float    prop_delay_ns;
	float    oneway_range_m;
	int32_t  pre_xtal_ppb;
	int32_t  post_xtal_ppb;
	bool     persist_recommended;
} noclock_twoway_t;

typedef struct {
	int32_t  dither_cyc;
	uint16_t ta;
	uint8_t  hit;
} noclock_twtt_probe_t;

typedef struct {
	bool     ok;
	uint32_t n_probes;
	uint32_t n_hits;
	uint32_t n_transitions;
	double   mu_ta;
	double   mu_ta_se;
	double   rtt_ns;
	double   rtt_se_ns;
	double   prop_delay_ns;
	double   prop_delay_se_ns;
	double   oneway_range_m;
	double   oneway_range_se_m;
	double   correlator_jitter_ns;
	double   correlator_jitter_se_ns;
	double   free_slope_per_cyc;
	double   free_slope_ratio;
	double   passive_bias_reduction_x;
	double   ta_superres_x;
	double   deviance_g2;
} noclock_twtt_fit_t;

typedef struct {
	bool               ok;
	noclock_twtt_fit_t twtt;
	double             bridge_s;
	double             y_bridge_ppb;
	double             delta_y_shock_ppb;
	double             delta_mean_y_ppb;
	double             delta_drift_ppb_per_s;
	double             delta_temp_c;
	double             tdev_min_pre_ns;
	double             tdev_min_post_ns;
	double             hdev_min_pre;
	double             hdev_min_post;
	double             epoch_unc_stat_ns;
} noclock_twtt_report_t;

int noclock_twoway_on_rar(const softsim_gate_t *g, noclock_twoway_t *st,
			  uint16_t rar_ta, float rx_turnaround_ns);
int noclock_twoway_on_ta_cmd(const softsim_gate_t *g, noclock_twoway_t *st,
			     uint8_t ta_cmd, float fine_crs_ns);
int noclock_twoway_update_xtal(noclock_twoway_t *st, int32_t measured_ppb,
			       int32_t threshold_ppb);

int noclock_twoway_vernier_fit(const softsim_gate_t *g,
			       const noclock_twtt_probe_t *probes,
			       size_t n_probes, noclock_twtt_fit_t *out);
int noclock_twoway_compare_dwells(const noclock_dwell_res_t *pre,
				  const noclock_dwell_res_t *post,
				  const noclock_twtt_fit_t *twtt,
				  double bridge_s, double y_bridge_ppb,
				  double temp_pre_c, double temp_post_c,
				  noclock_twtt_report_t *out);
int noclock_format_twtt_json(const noclock_twtt_report_t *r, char *buf, int max_len);

#endif /* NOCLOCK_TWOWAY_H_ */
