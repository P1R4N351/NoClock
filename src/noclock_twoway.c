/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* NoClock v1.2.0: SoftSIM-gated two-way TA, sub-quantum Bernoulli probit TWTT
 * MLE, and pre/post-TX dwell comparison. NASA P10, 0 B static .data/.bss. */
#include "noclock_twoway.h"

#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define NC_TA_RTT_NS     (1000000.0 / 1920.0)
#define NC_TA_RANGE_M    78.070946
#define NC_TA_SLOPE_CYC  (1.0 / 125.0)
#define NC_INV_SQRT2     0.70710678118654752440
#define NC_INV_SQRT2PI   0.39894228040143267794

int noclock_twoway_on_rar(const softsim_gate_t *g, noclock_twoway_t *st,
			  uint16_t rar_ta, float rx_turnaround_ns)
{
	const int rc = softsim_gate_require_tx(g);
	if (rc != 0) return rc;
	if (!st || rar_ta > 1282U) return -EINVAL;
	st->rar_ta = rar_ta;
	st->current_ta = rar_ta;
	st->oneway_range_m = softsim_ta_to_range_m(rar_ta);
	float rtt_ns = softsim_ta_to_rtt_ns(rar_ta) - rx_turnaround_ns;
	if (rtt_ns < 0.0f) rtt_ns = 0.0f;
	st->prop_delay_ns = 0.5f * rtt_ns;
	return 0;
}

int noclock_twoway_on_ta_cmd(const softsim_gate_t *g, noclock_twoway_t *st,
			     uint8_t ta_cmd, float fine_crs_ns)
{
	const int rc = softsim_gate_require_tx(g);
	if (rc != 0) return rc;
	if (!st || ta_cmd > 63U) return -EINVAL;
	st->current_ta = softsim_apply_ta_cmd(st->current_ta, ta_cmd);
	st->ta_cmd_count++;
	st->oneway_range_m = softsim_ta_to_range_m(st->current_ta) + fine_crs_ns * 0.299792458f;
	st->prop_delay_ns = 0.5f * softsim_ta_to_rtt_ns(st->current_ta) + fine_crs_ns;
	return 0;
}

int noclock_twoway_update_xtal(noclock_twoway_t *st, int32_t measured_ppb,
			       int32_t threshold_ppb)
{
	if (!st || threshold_ppb < 0) return -EINVAL;
	const int32_t diff = measured_ppb - st->pre_xtal_ppb;
	st->post_xtal_ppb = measured_ppb;
	st->persist_recommended = (labs((long)diff) > (long)threshold_ppb);
	return st->persist_recommended ? 1 : 0;
}

static double norm_cdf(double z) { return 0.5 * erfc(-z * NC_INV_SQRT2); }
static double norm_pdf(double z) { return NC_INV_SQRT2PI * exp(-0.5 * z * z); }

static double clip_prob(double p)
{
	if (p < 1e-12) return 1e-12;
	if (p > 1.0 - 1e-12) return 1.0 - 1e-12;
	return p;
}

static int collect_thresh(const noclock_twtt_probe_t *p, size_t n,
			  uint16_t thresh[NOCLOCK_TWTT_MAX_THRESH], uint32_t *n_hits)
{
	uint16_t lo = 65535U, hi = 0U;
	uint32_t hits = 0U;
	for (size_t i = 0; i < n; i++) {
		if (!p[i].hit || p[i].ta > 1282U) continue;
		hits++;
		if (p[i].ta < lo) lo = p[i].ta;
		if (p[i].ta > hi) hi = p[i].ta;
	}
	*n_hits = hits;
	if (hits < 2U || hi <= lo) return 0;
	int nt = 0;
	for (uint32_t t = (uint32_t)lo + 1U; t <= (uint32_t)hi && nt < (int)NOCLOCK_TWTT_MAX_THRESH; t++) {
		thresh[nt++] = (uint16_t)t;
	}
	return nt;
}

static void probit_accum(const noclock_twtt_probe_t *p, size_t n,
			 const uint16_t *thresh, int nt, bool free_slope,
			 double b0, double b1, double b2,
			 double g[3], double h[3][3])
{
	const int dim = free_slope ? 3 : 2;
	memset(g, 0, sizeof(double) * 3U);
	memset(h, 0, sizeof(double) * 9U);
	for (size_t i = 0; i < n; i++) {
		if (!p[i].hit) continue;
		for (int k = 0; k < nt; k++) {
			const double y = (p[i].ta >= thresh[k]) ? 1.0 : 0.0;
			const double x1 = (double)thresh[k] - 0.5;
			const double x2 = (double)p[i].dither_cyc;
			const double sl = free_slope ? b2 : (b1 * NC_TA_SLOPE_CYC);
			const double pr = clip_prob(norm_cdf(b0 - b1 * x1 + sl * x2));
			const double phi = norm_pdf(b0 - b1 * x1 + sl * x2);
			const double w = (phi * phi) / (pr * (1.0 - pr));
			const double r = (y - pr) * phi / (pr * (1.0 - pr));
			const double j[3] = {1.0, -x1 + (free_slope ? 0.0 : NC_TA_SLOPE_CYC * x2), x2};
			for (int a = 0; a < dim; a++) {
				g[a] += r * j[a];
				for (int b = 0; b < dim; b++) h[a][b] += w * j[a] * j[b];
			}
		}
	}
}

static void mat_inv_small(const double h[3][3], int dim, double inv[3][3])
{
	double aug[3][6] = {{0}};
	memset(inv, 0, sizeof(double) * 9U);
	for (int a = 0; a < dim; a++) {
		for (int b = 0; b < dim; b++) aug[a][b] = h[a][b];
		aug[a][a] += 1e-12;
		aug[a][3 + a] = 1.0;
	}
	for (int col = 0; col < dim; col++) {
		const double piv = aug[col][col];
		if (fabs(piv) < 1e-18) return;
		for (int c = 0; c < 6; c++) aug[col][c] /= piv;
		for (int row = 0; row < dim; row++) {
			if (row == col) continue;
			const double f = aug[row][col];
			for (int c = 0; c < 6; c++) aug[row][c] -= f * aug[col][c];
		}
	}
	for (int a = 0; a < dim; a++) {
		for (int b = 0; b < dim; b++) inv[a][b] = aug[a][3 + b];
	}
}

static void probit_irls(const noclock_twtt_probe_t *p, size_t n,
			const uint16_t *thresh, int nt, bool free_slope,
			double *b0_out, double *b1_out, double *b2_out,
			double cov[3][3])
{
	const int dim = free_slope ? 3 : 2;
	double mean_ta = 0.0, cnt = 0.0;
	for (size_t i = 0; i < n; i++) {
		if (p[i].hit) { mean_ta += (double)p[i].ta; cnt += 1.0; }
	}
	double b0 = (cnt > 0.0) ? (mean_ta / cnt) : 0.0, b1 = 1.0, b2 = 0.0;
	double g[3], h[3][3], inv[3][3];
	for (int iter = 0; iter < 40; iter++) {
		probit_accum(p, n, thresh, nt, free_slope, b0, b1, b2, g, h);
		for (int a = 0; a < dim; a++) h[a][a] += 1e-9;
		mat_inv_small(h, dim, inv);
		double d[3] = {0.0, 0.0, 0.0};
		for (int a = 0; a < dim; a++) {
			for (int b = 0; b < dim; b++) d[a] += inv[a][b] * g[b];
		}
		b0 += d[0];
		b1 += d[1];
		if (b1 < 0.05) b1 = 0.05;
		if (b1 > 40.0) b1 = 40.0;
		if (free_slope) b2 += d[2];
		if (fabs(d[0]) + fabs(d[1]) + (free_slope ? fabs(d[2]) : 0.0) < 1e-9) break;
	}
	*b0_out = b0;
	*b1_out = b1;
	*b2_out = free_slope ? b2 : (b1 * NC_TA_SLOPE_CYC);
	probit_accum(p, n, thresh, nt, free_slope, b0, b1, *b2_out, g, h);
	mat_inv_small(h, dim, cov);
}

static double probit_deviance(const noclock_twtt_probe_t *p, size_t n,
			      const uint16_t *thresh, int nt,
			      double b0, double b1, double b2)
{
	double g2 = 0.0;
	for (size_t i = 0; i < n; i++) {
		if (!p[i].hit) continue;
		for (int k = 0; k < nt; k++) {
			const double eta = b0 - b1 * ((double)thresh[k] - 0.5) + b2 * (double)p[i].dither_cyc;
			const double pr = clip_prob(norm_cdf(eta));
			g2 += -2.0 * (p[i].ta >= thresh[k] ? log(pr) : log(1.0 - pr));
		}
	}
	return g2;
}

int noclock_twoway_vernier_fit(const softsim_gate_t *g,
			       const noclock_twtt_probe_t *probes,
			       size_t n_probes, noclock_twtt_fit_t *out)
{
	const int rc = softsim_gate_require_tx(g);
	if (rc != 0) return rc;
	if (!probes || !out || n_probes == 0U || n_probes > NOCLOCK_TWTT_MAX_PROBES) return -EINVAL;
	memset(out, 0, sizeof(*out));
	out->n_probes = (uint32_t)n_probes;
	uint16_t thresh[NOCLOCK_TWTT_MAX_THRESH];
	const int nt = collect_thresh(probes, n_probes, thresh, &out->n_hits);
	out->n_transitions = (uint32_t)nt;
	if (nt < 1) return -ENODATA;
	double b0 = 0.0, b1 = 1.0, b2 = 0.0, cov[3][3];
	probit_irls(probes, n_probes, thresh, nt, false, &b0, &b1, &b2, cov);
	const double mu_ta = b0 / b1, sig_ta = 1.0 / b1;
	const double dm0 = 1.0 / b1, dm1 = -b0 / (b1 * b1);
	const double var_mu = dm0 * dm0 * cov[0][0] + 2.0 * dm0 * dm1 * cov[0][1] + dm1 * dm1 * cov[1][1];
	const double var_sig = cov[1][1] / (b1 * b1 * b1 * b1);
	out->mu_ta = mu_ta;
	out->mu_ta_se = (var_mu > 0.0) ? sqrt(var_mu) : 0.0;
	out->rtt_ns = mu_ta * NC_TA_RTT_NS;
	out->rtt_se_ns = out->mu_ta_se * NC_TA_RTT_NS;
	out->prop_delay_ns = 0.5 * out->rtt_ns;
	out->prop_delay_se_ns = 0.5 * out->rtt_se_ns;
	out->oneway_range_m = mu_ta * NC_TA_RANGE_M;
	out->oneway_range_se_m = out->mu_ta_se * NC_TA_RANGE_M;
	out->correlator_jitter_ns = sig_ta * NC_TA_RTT_NS;
	out->correlator_jitter_se_ns = (var_sig > 0.0 ? sqrt(var_sig) : 0.0) * NC_TA_RTT_NS;
	out->deviance_g2 = probit_deviance(probes, n_probes, thresh, nt, b0, b1, b2);
	out->ta_superres_x = (out->oneway_range_se_m > 1e-6) ? (NC_TA_RANGE_M / out->oneway_range_se_m) : 0.0;
	out->passive_bias_reduction_x = (out->prop_delay_se_ns > 1e-6) ? (out->prop_delay_ns / out->prop_delay_se_ns) : 0.0;
	double f0 = 0.0, f1 = 1.0, f2 = 0.0, fcov[3][3];
	probit_irls(probes, n_probes, thresh, nt, true, &f0, &f1, &f2, fcov);
	out->free_slope_per_cyc = (f1 > 1e-9) ? (f2 / f1) : 0.0;
	out->free_slope_ratio = out->free_slope_per_cyc / NC_TA_SLOPE_CYC;
	out->ok = isfinite(out->mu_ta) && isfinite(out->prop_delay_ns) && out->prop_delay_se_ns > 0.0;
	return out->ok ? 0 : -ERANGE;
}

static void min_stability(const noclock_dwell_res_t *d, double *tdev_min, double *hdev_min)
{
	*tdev_min = NAN;
	*hdev_min = NAN;
	if (!d) return;
	for (int i = 0; i < d->n_taus && i < NOCLOCK_MAX_TAUS; i++) {
		const noclock_tau_pt_t *t = &d->taus[i];
		if (t->n_mdev >= 2 && t->tdev_ns > 0.0 && (!isfinite(*tdev_min) || t->tdev_ns < *tdev_min)) {
			*tdev_min = t->tdev_ns;
		}
		if (t->n_hdev >= 2 && t->hdev > 0.0 && (!isfinite(*hdev_min) || t->hdev < *hdev_min)) {
			*hdev_min = t->hdev;
		}
	}
}

int noclock_twoway_compare_dwells(const noclock_dwell_res_t *pre,
				  const noclock_dwell_res_t *post,
				  const noclock_twtt_fit_t *twtt,
				  double bridge_s, double y_bridge_ppb,
				  double temp_pre_c, double temp_post_c,
				  noclock_twtt_report_t *out)
{
	if (!pre || !post || !twtt || !out) return -EINVAL;
	memset(out, 0, sizeof(*out));
	out->twtt = *twtt;
	out->bridge_s = bridge_s;
	out->y_bridge_ppb = y_bridge_ppb;
	out->delta_y_shock_ppb = post->kf.y_start_ppb - pre->kf.y_end_ppb;
	out->delta_mean_y_ppb = post->mean_y_time_ppb - pre->mean_y_time_ppb;
	out->delta_drift_ppb_per_s = post->kf.drift_ppb_per_s - pre->kf.drift_ppb_per_s;
	out->delta_temp_c = (isfinite(temp_pre_c) && isfinite(temp_post_c) &&
			     temp_pre_c > -40.0 && temp_post_c > -40.0) ? (temp_post_c - temp_pre_c) : NAN;
	min_stability(pre, &out->tdev_min_pre_ns, &out->hdev_min_pre);
	min_stability(post, &out->tdev_min_post_ns, &out->hdev_min_post);
	out->epoch_unc_stat_ns = (twtt->ok && isfinite(out->tdev_min_post_ns)) ?
				 hypot(twtt->prop_delay_se_ns, out->tdev_min_post_ns) : NAN;
	out->ok = twtt->ok && isfinite(out->epoch_unc_stat_ns);
	return out->ok ? 0 : -ENODATA;
}

static const char *jnum(double v, char tmp[32])
{
	if (!isfinite(v)) return "null";
	(void)snprintf(tmp, 32, "%.6f", v);
	return tmp;
}

static const char *jsci(double v, char tmp[32])
{
	if (!isfinite(v)) return "null";
	(void)snprintf(tmp, 32, "%.6e", v);
	return tmp;
}

int noclock_format_twtt_json(const noclock_twtt_report_t *r, char *buf, int max_len)
{
	if (!r || !buf || max_len < 256) return -1;
	char b[16][32], c[11][32];
	const noclock_twtt_fit_t *t = &r->twtt;
	int off = snprintf(
		buf, (size_t)max_len,
		"{\"ok\":%s,\"n_probes\":%u,\"n_hits\":%u,\"n_transitions\":%u,"
		"\"mu_ta\":%s,\"mu_ta_se\":%s,\"rtt_ns\":%s,\"rtt_se_ns\":%s,"
		"\"prop_delay_ns\":%s,\"prop_delay_se_ns\":%s,"
		"\"oneway_range_m\":%s,\"oneway_range_se_m\":%s,"
		"\"correlator_jitter_ns\":%s,\"correlator_jitter_se_ns\":%s,"
		"\"free_slope_per_cyc\":%s,\"free_slope_ratio\":%s,"
		"\"passive_bias_reduction_x\":%s,\"ta_superres_x\":%s,\"deviance_g2\":%s,",
		r->ok ? "true" : "false", (unsigned)t->n_probes, (unsigned)t->n_hits, (unsigned)t->n_transitions,
		jnum(t->mu_ta, b[0]), jnum(t->mu_ta_se, b[1]),
		jnum(t->rtt_ns, b[2]), jnum(t->rtt_se_ns, b[3]),
		jnum(t->prop_delay_ns, b[4]), jnum(t->prop_delay_se_ns, b[5]),
		jnum(t->oneway_range_m, b[6]), jnum(t->oneway_range_se_m, b[7]),
		jnum(t->correlator_jitter_ns, b[8]), jnum(t->correlator_jitter_se_ns, b[9]),
		jsci(t->free_slope_per_cyc, b[10]), jnum(t->free_slope_ratio, b[11]),
		jnum(t->passive_bias_reduction_x, b[12]), jnum(t->ta_superres_x, b[13]),
		jnum(t->deviance_g2, b[14]));
	if (off < 0 || off >= max_len) return -1;
	const int m = snprintf(
		buf + off, (size_t)(max_len - off),
		"\"bridge_s\":%s,\"y_bridge_ppb\":%s,"
		"\"delta_y_shock_ppb\":%s,\"delta_mean_y_ppb\":%s,"
		"\"delta_drift_ppb_per_s\":%s,\"delta_temp_c\":%s,"
		"\"tdev_min_pre_ns\":%s,\"tdev_min_post_ns\":%s,"
		"\"hdev_min_pre\":%s,\"hdev_min_post\":%s,\"epoch_unc_stat_ns\":%s}",
		jnum(r->bridge_s, c[0]), jnum(r->y_bridge_ppb, c[1]),
		jnum(r->delta_y_shock_ppb, c[2]), jnum(r->delta_mean_y_ppb, c[3]),
		jnum(r->delta_drift_ppb_per_s, c[4]), jnum(r->delta_temp_c, c[5]),
		jnum(r->tdev_min_pre_ns, c[6]), jnum(r->tdev_min_post_ns, c[7]),
		jsci(r->hdev_min_pre, c[8]), jsci(r->hdev_min_post, c[9]),
		jnum(r->epoch_unc_stat_ns, c[10]));
	if (m < 0 || off + m >= max_len) return -1;
	return off + m;
}
