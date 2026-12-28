/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* NoClock v1.0.0: Overlapping ADEV/HDEV/MDEV/TDEV metrology, 3-state Joseph-form
 * Kalman clock discipline + holdover evaluator, bracketed multi-band forensics,
 * and strict zero-PII RFC-8259 JSON formatters. Zero heap, 0 B .data/.bss. */
#include "noclock.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define NC_KF_Q1 1.0e-18
#define NC_KF_Q2 1.0e-19
#define NC_KF_Q3 1.0e-21
#define NC_KF_R  1.0e-16 /* (10 ns)^2 */

static double safe_d(double v) { return isfinite(v) ? v : 0.0; }

static void compute_tau_pt(const double *x_s, const uint8_t *valid, int n,
			   double t0_s, int m, noclock_tau_pt_t *pt)
{
	memset(pt, 0, sizeof(*pt));
	pt->m = m;
	pt->tau_s = (double)m * t0_s;
	double sa = 0.0, sh = 0.0, sm = 0.0;
	int na = 0, nh = 0, nm = 0;
	for (int i = 0; i + 2 * m < n; i++) {
		if (valid[i] && valid[i + m] && valid[i + 2 * m]) {
			const double d2 = x_s[i + 2 * m] - 2.0 * x_s[i + m] + x_s[i];
			sa += d2 * d2;
			na++;
		}
	}
	for (int i = 0; i + 3 * m < n; i++) {
		if (valid[i] && valid[i + m] && valid[i + 2 * m] && valid[i + 3 * m]) {
			const double d3 = x_s[i + 3 * m] - 3.0 * x_s[i + 2 * m] +
					  3.0 * x_s[i + m] - x_s[i];
			sh += d3 * d3;
			nh++;
		}
	}
	const int req = (4 * m + 4) / 5;
	for (int i = 0; i + 3 * m - 1 < n; i++) {
		double inn = 0.0;
		int nv = 0;
		for (int j = 0; j < m; j++) {
			const int k = i + j;
			if (valid[k] && valid[k + m] && valid[k + 2 * m]) {
				inn += x_s[k + 2 * m] - 2.0 * x_s[k + m] + x_s[k];
				nv++;
			}
		}
		if (nv >= req && nv > 0) {
			const double mu = inn / (double)nv;
			sm += mu * mu;
			nm++;
		}
	}
	const double tau2 = pt->tau_s * pt->tau_s;
	pt->n_adev = na;
	pt->n_hdev = nh;
	pt->n_mdev = nm;
	if (na >= 2 && tau2 > 0.0) pt->adev = sqrt(sa / (2.0 * tau2 * (double)na));
	if (nh >= 2 && tau2 > 0.0) pt->hdev = sqrt(sh / (6.0 * tau2 * (double)nh));
	if (nm >= 2 && tau2 > 0.0) {
		pt->mdev = sqrt(sm / (2.0 * tau2 * (double)nm));
		pt->tdev_ns = (pt->tau_s / sqrt(3.0)) * pt->mdev * 1.0e9;
	}
}

static bool ols_line(const double *x_s, const uint8_t *valid, int lo, int hi,
		     double t0_s, double *a_out, double *b_out)
{
	double st = 0.0, sx = 0.0, stt = 0.0, stx = 0.0;
	int cnt = 0;
	for (int k = lo; k < hi; k++) {
		if (!valid[k]) continue;
		const double t = (double)(k - lo) * t0_s;
		st += t; sx += x_s[k];
		stt += t * t; stx += t * x_s[k];
		cnt++;
	}
	if (cnt < 2) return false;
	const double den = (double)cnt * stt - st * st;
	if (fabs(den) < 1e-24) return false;
	const double b = ((double)cnt * stx - st * sx) / den;
	const double a = (sx - b * st) / (double)cnt;
	if (a_out) *a_out = a;
	if (b_out) *b_out = b;
	return true;
}

static bool solve_3x3(double m[3][3], double rhs[3], double sol[3])
{
	double a[3][4];
	for (int r = 0; r < 3; r++) {
		for (int c = 0; c < 3; c++) a[r][c] = m[r][c];
		a[r][3] = rhs[r];
	}
	for (int col = 0; col < 3; col++) {
		int piv = col;
		for (int r = col + 1; r < 3; r++) {
			if (fabs(a[r][col]) > fabs(a[piv][col])) piv = r;
		}
		if (fabs(a[piv][col]) < 1e-24) return false;
		if (piv != col) {
			for (int c = col; c < 4; c++) {
				const double tmp = a[col][c];
				a[col][c] = a[piv][c];
				a[piv][c] = tmp;
			}
		}
		for (int r = 0; r < 3; r++) {
			if (r == col) continue;
			const double f = a[r][col] / a[col][col];
			for (int c = col; c < 4; c++) a[r][c] -= f * a[col][c];
		}
	}
	for (int i = 0; i < 3; i++) sol[i] = a[i][3] / a[i][i];
	return true;
}

static double quad_drift_ppb_per_s(const double *x_s, const uint8_t *valid,
				   int lo, int hi, double t0_s)
{
	double m[3][3] = { { 0.0 } };
	double rhs[3] = { 0.0 };
	int cnt = 0;
	for (int k = lo; k < hi; k++) {
		if (!valid[k]) continue;
		const double t = (double)(k - lo) * t0_s;
		const double p[3] = { 1.0, t, 0.5 * t * t };
		for (int r = 0; r < 3; r++) {
			rhs[r] += p[r] * x_s[k];
			for (int c = 0; c < 3; c++) m[r][c] += p[r] * p[c];
		}
		cnt++;
	}
	double sol[3] = { 0.0 };
	if (cnt < 6 || !solve_3x3(m, rhs, sol)) return 0.0;
	return sol[2] * 1.0e9;
}

typedef struct {
	double s[3];
	double p[3][3];
} kf_state_t;

static void kf_predict(kf_state_t *kf, double dt)
{
	const double dt2 = dt * dt;
	const double dt3 = dt2 * dt;
	const double dt4 = dt3 * dt;
	const double dt5 = dt4 * dt;
	const double f[3][3] = {
		{ 1.0, dt, 0.5 * dt2 },
		{ 0.0, 1.0, dt },
		{ 0.0, 0.0, 1.0 },
	};
	const double s0 = kf->s[0] + dt * kf->s[1] + 0.5 * dt2 * kf->s[2];
	const double s1 = kf->s[1] + dt * kf->s[2];
	kf->s[0] = s0; kf->s[1] = s1;
	double fp[3][3] = { { 0.0 } }, np[3][3] = { { 0.0 } };
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			fp[i][j] = f[i][0] * kf->p[0][j] + f[i][1] * kf->p[1][j] + f[i][2] * kf->p[2][j];
		}
	}
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			np[i][j] = fp[i][0] * f[j][0] + fp[i][1] * f[j][1] + fp[i][2] * f[j][2];
		}
	}
	np[0][0] += NC_KF_Q1 * dt + NC_KF_Q2 * dt3 / 3.0 + NC_KF_Q3 * dt5 / 20.0;
	np[0][1] += NC_KF_Q2 * dt2 / 2.0 + NC_KF_Q3 * dt4 / 8.0;
	np[1][0] += NC_KF_Q2 * dt2 / 2.0 + NC_KF_Q3 * dt4 / 8.0;
	np[0][2] += NC_KF_Q3 * dt3 / 6.0;
	np[2][0] += NC_KF_Q3 * dt3 / 6.0;
	np[1][1] += NC_KF_Q2 * dt + NC_KF_Q3 * dt3 / 3.0;
	np[1][2] += NC_KF_Q3 * dt2 / 2.0;
	np[2][1] += NC_KF_Q3 * dt2 / 2.0;
	np[2][2] += NC_KF_Q3 * dt;
	memcpy(kf->p, np, sizeof(np));
}

static double kf_update(kf_state_t *kf, double z)
{
	const double inn = z - kf->s[0];
	const double sc = kf->p[0][0] + NC_KF_R;
	const double k[3] = { kf->p[0][0] / sc, kf->p[1][0] / sc, kf->p[2][0] / sc };
	for (int i = 0; i < 3; i++) kf->s[i] += k[i] * inn;
	const double ikh[3][3] = {
		{ 1.0 - k[0], 0.0, 0.0 },
		{ -k[1], 1.0, 0.0 },
		{ -k[2], 0.0, 1.0 },
	};
	double t[3][3] = { { 0.0 } }, np[3][3] = { { 0.0 } };
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			t[i][j] = ikh[i][0] * kf->p[0][j] + ikh[i][1] * kf->p[1][j] + ikh[i][2] * kf->p[2][j];
		}
	}
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			np[i][j] = t[i][0] * ikh[j][0] + t[i][1] * ikh[j][1] +
				   t[i][2] * ikh[j][2] + k[i] * NC_KF_R * k[j];
		}
	}
	memcpy(kf->p, np, sizeof(np));
	return inn;
}

static double innov_p95_bisect(const double *x_s, const uint8_t *valid,
			       int n_slots, double t0_s, int init_end,
			       double s0[3], double max_abs_ns)
{
	double lo = 0.0, hi = (max_abs_ns > 1.0) ? max_abs_ns : 1.0;
	for (int iter = 0; iter < 32; iter++) {
		const double mid = 0.5 * (lo + hi);
		kf_state_t kf = { { s0[0], s0[1], s0[2] }, { { 0.0 } } };
		kf.p[0][0] = 6.25e-16;
		kf.p[1][1] = 4.0e-14;
		kf.p[2][2] = 2.5e-15;
		int prev_k = init_end, tot = 0, below = 0;
		for (int k = init_end + 1; k < n_slots; k++) {
			if (!valid[k]) continue;
			kf_predict(&kf, (double)(k - prev_k) * t0_s);
			const double ins = fabs(kf_update(&kf, x_s[k])) * 1.0e9;
			prev_k = k;
			if (k >= init_end + 10) {
				tot++;
				if (ins <= mid) below++;
			}
		}
		if (tot > 0 && (double)below >= 0.95 * (double)tot) hi = mid;
		else lo = mid;
	}
	return 0.5 * (lo + hi);
}

static void eval_holdover(const double *x_s, const uint8_t *valid, int n_slots,
			  double t0_s, int freeze_k, const double snap[3],
			  noclock_kf_res_t *out)
{
	double s2 = 0.0, s3 = 0.0;
	double raw_end = 0.0, e2_end = 0.0, e3_end = 0.0, dur = 0.0;
	int cnt = 0;
	for (int k = freeze_k + 1; k < n_slots; k++) {
		if (!valid[k]) continue;
		const double dt = (double)(k - freeze_k) * t0_s;
		const double er = (x_s[k] - x_s[freeze_k]) * 1.0e9;
		const double e2 = (x_s[k] - (snap[0] + snap[1] * dt)) * 1.0e9;
		const double e3 = (x_s[k] - (snap[0] + snap[1] * dt + 0.5 * snap[2] * dt * dt)) * 1.0e9;
		s2 += e2 * e2;
		s3 += e3 * e3;
		raw_end = er; e2_end = e2; e3_end = e3; dur = dt;
		cnt++;
	}
	if (cnt < 2) return;
	out->holdover_dur_s = dur;
	out->holdover_raw_end_ns = raw_end;
	out->holdover_2state_end_ns = e2_end;
	out->holdover_2state_rms_ns = sqrt(s2 / (double)cnt);
	out->holdover_3state_end_ns = e3_end;
	out->holdover_3state_rms_ns = sqrt(s3 / (double)cnt);
}

static bool kf_init_from_ols(const double *x_s, const uint8_t *valid, int n_slots,
			     double t0_s, int n_valid, int *init_end_out,
			     double s0_out[3], kf_state_t *kf_out)
{
	int init_end = 0, seen = 0, init_need = n_valid / 5;
	if (init_need > 20) init_need = 20;
	if (init_need < 6) init_need = 6;
	for (int k = 0; k < n_slots && seen < init_need; k++) {
		if (valid[k]) { seen++; init_end = k; }
	}
	double a0 = 0.0, b0 = 0.0;
	if (!ols_line(x_s, valid, 0, init_end + 1, t0_s, &a0, &b0)) return false;
	s0_out[0] = a0 + b0 * (double)init_end * t0_s;
	s0_out[1] = b0;
	s0_out[2] = 0.0;
	memset(kf_out, 0, sizeof(*kf_out));
	kf_out->s[0] = s0_out[0];
	kf_out->s[1] = s0_out[1];
	kf_out->p[0][0] = 6.25e-16;
	kf_out->p[1][1] = 4.0e-14;
	kf_out->p[2][2] = 2.5e-15;
	*init_end_out = init_end;
	return true;
}

static void run_kalman_discipline(const double *x_s, const uint8_t *valid,
				  const double *y_rf, const uint8_t *rf_valid,
				  int n_slots, double t0_s, int n_valid,
				  noclock_kf_res_t *out)
{
	memset(out, 0, sizeof(*out));
	int init_end = 0;
	double s0[3] = { 0.0 };
	kf_state_t kf;
	if (!kf_init_from_ols(x_s, valid, n_slots, t0_s, n_valid, &init_end, s0, &kf)) return;
	const int split_k = (2 * n_slots) / 3;
	int prev_k = init_end, freeze_k = init_end, n_inn = 0, n_rf = 0;
	double snap[3] = { s0[0], s0[1], s0[2] };
	double inn_s2 = 0.0, max_inn = 0.0, rfd = 0.0, rfd2 = 0.0;
	double raw_pk = 0.0, raw_end = 0.0;
	for (int k = init_end + 1; k < n_slots; k++) {
		if (!valid[k]) continue;
		kf_predict(&kf, (double)(k - prev_k) * t0_s);
		const double ins = kf_update(&kf, x_s[k]) * 1.0e9;
		prev_k = k;
		const double raw_ns = (x_s[k] - x_s[init_end]) * 1.0e9;
		if (fabs(raw_ns) > raw_pk) raw_pk = fabs(raw_ns);
		raw_end = raw_ns;
		if (k >= init_end + 10) {
			inn_s2 += ins * ins;
			if (fabs(ins) > max_inn) max_inn = fabs(ins);
			n_inn++;
			if (y_rf && rf_valid && rf_valid[k]) {
				const double diff = y_rf[k] - kf.s[1] * 1.0e9;
				rfd += diff; rfd2 += diff * diff; n_rf++;
			}
		}
		if (k <= split_k) {
			freeze_k = k;
			snap[0] = kf.s[0]; snap[1] = kf.s[1]; snap[2] = kf.s[2];
		}
	}
	if (n_inn < 2) return;
	out->ok = true; out->n_used = n_inn;
	out->raw_wander_peak_ns = raw_pk; out->raw_wander_end_ns = raw_end;
	out->innov_rms_ns = sqrt(inn_s2 / (double)n_inn);
	out->innov_p95_ns = innov_p95_bisect(x_s, valid, n_slots, t0_s, init_end, s0, max_inn);
	out->y_start_ppb = s0[1] * 1.0e9; out->y_end_ppb = kf.s[1] * 1.0e9;
	out->drift_ppb_per_s = kf.s[2] * 1.0e9;
	out->drift_first_half_ppb_per_s = quad_drift_ppb_per_s(x_s, valid, 0, n_slots / 2, t0_s);
	out->drift_second_half_ppb_per_s = quad_drift_ppb_per_s(x_s, valid, n_slots / 2, n_slots, t0_s);
	out->n_rf_cmp = n_rf;
	if (n_rf > 0) { out->rf_vs_kf_mean_ppb = rfd / (double)n_rf; out->rf_vs_kf_rms_ppb = sqrt(rfd2 / (double)n_rf); }
	eval_holdover(x_s, valid, n_slots, t0_s, freeze_k, snap, out);
}

int noclock_metro_compute(const double *x_s, const uint8_t *valid,
			  const double *y_rf_ppb, const uint8_t *rf_valid,
			  int n_slots, double t0_s, noclock_dwell_res_t *res)
{
	if (!x_s || !valid || !res || n_slots < 16 || n_slots > NOCLOCK_MAX_PTS || t0_s <= 0.0) {
		return -1;
	}
	res->t0_step_s = t0_s;
	res->n_slots = n_slots;
	int n_valid = 0, n_rf = 0;
	double rf_sum = 0.0;
	for (int k = 0; k < n_slots; k++) {
		if (valid[k]) n_valid++;
		if (y_rf_ppb && rf_valid && rf_valid[k]) { rf_sum += y_rf_ppb[k]; n_rf++; }
	}
	res->n_valid = n_valid;
	res->valid_pct = 100.0f * (float)n_valid / (float)n_slots;
	if (n_valid < 16) return -2;
	double a = 0.0, b = 0.0;
	if (ols_line(x_s, valid, 0, n_slots, t0_s, &a, &b)) {
		res->mean_y_time_ppb = b * 1.0e9;
	}
	res->mean_y_rf_ppb = (n_rf > 0) ? (rf_sum / (double)n_rf) : 0.0;
	res->delta_rf_time_ppb = res->mean_y_time_ppb - res->mean_y_rf_ppb;
	static const int strides[NOCLOCK_MAX_TAUS] = { 1, 2, 4, 8, 16, 32, 64, 128, 192, 256 };
	int nt = 0;
	for (int i = 0; i < NOCLOCK_MAX_TAUS; i++) {
		if (2 * strides[i] >= n_slots) break;
		noclock_tau_pt_t pt;
		compute_tau_pt(x_s, valid, n_slots, t0_s, strides[i], &pt);
		if (pt.n_adev >= 2 && nt < NOCLOCK_MAX_TAUS) res->taus[nt++] = pt;
	}
	res->n_taus = nt;
	run_kalman_discipline(x_s, valid, y_rf_ppb, rf_valid, n_slots, t0_s, n_valid, &res->kf);
	res->ok = (nt > 0 && res->kf.ok);
	return res->ok ? 0 : -2;
}

void noclock_forensics_finalize(noclock_forensics_t *f)
{
	if (!f || f->n_bands <= 0 || f->n_bands > NOCLOCK_MAX_BANDS) return;
	int a1 = -1, a2 = -1;
	for (int i = 0; i < f->n_bands; i++) {
		if (f->bands[i].ok && !f->bands[i].is_nr) { a1 = i; break; }
	}
	if (a1 < 0) { f->ok = false; return; }
	for (int i = f->n_bands - 1; i > a1; i--) {
		if (f->bands[i].ok && !f->bands[i].is_nr &&
		    f->bands[i].carrier_khz == f->bands[a1].carrier_khz) { a2 = i; break; }
	}
	f->anchor_a1_idx = a1;
	f->anchor_a2_idx = a2;
	f->anchor_span_s = (a2 >= 0) ? (f->bands[a2].t_mid_s - f->bands[a1].t_mid_s) : 0.0;
	f->anchor_drift_ppb_per_s = (a2 >= 0 && f->anchor_span_s > 0.1) ?
		((f->bands[a2].y_time_ppb - f->bands[a1].y_time_ppb) / f->anchor_span_s) : 0.0;
	double max_fe = 0.0, max_se = 0.0;
	for (int i = 0; i < f->n_bands; i++) {
		noclock_band_t *b = &f->bands[i];
		if (!b->ok) { b->verdict = NOCLOCK_VERDICT_INVALID; continue; }
		const double y_ref = f->bands[a1].y_time_ppb +
				     f->anchor_drift_ppb_per_s * (b->t_mid_s - f->bands[a1].t_mid_s);
		if (b->is_nr) {
			b->delta_self_ppb = 0.0;
			b->delta_frame_vs_anchor_ppb = 0.0;
			b->delta_rf_vs_anchor_ppb = y_ref - b->y_rf_ppb;
			b->verdict = (fabs(b->delta_rf_vs_anchor_ppb) > 80.0) ?
				NOCLOCK_VERDICT_RF_CARRIER_OFFSET : NOCLOCK_VERDICT_STRATUM1_LOCKED;
		} else {
			b->delta_self_ppb = b->y_time_ppb - b->y_rf_ppb;
			b->delta_frame_vs_anchor_ppb = y_ref - b->y_time_ppb;
			b->delta_rf_vs_anchor_ppb = y_ref - b->y_rf_ppb;
			if (fabs(b->delta_frame_vs_anchor_ppb) > 50.0) {
				b->verdict = NOCLOCK_VERDICT_FRAME_CLOCK_OFFSET;
			} else if (fabs(b->delta_rf_vs_anchor_ppb) > 80.0 ||
				   fabs(b->delta_self_ppb) > 80.0) {
				b->verdict = NOCLOCK_VERDICT_RF_CARRIER_OFFSET;
			} else {
				b->verdict = NOCLOCK_VERDICT_STRATUM1_LOCKED;
			}
			if (fabs(b->delta_frame_vs_anchor_ppb) > max_fe) max_fe = fabs(b->delta_frame_vs_anchor_ppb);
			if (fabs(b->delta_self_ppb) > max_se) max_se = fabs(b->delta_self_ppb);
		}
	}
	f->max_lte_frame_err_ppb = max_fe;
	f->max_lte_self_err_ppb = max_se;
	f->ok = true;
}

int noclock_format_dwell_json(const noclock_dwell_res_t *r, char *buf, int max_len)
{
	if (!r || !buf || max_len < 64) return -1;
	int pos = snprintf(buf, (size_t)max_len,
		"{\"ok\":%s,\"ver\":\"" NOCLOCK_VERSION "\",\"f_khz\":%lu,\"pci\":%d,\"nprb\":%d,"
		"\"ports\":%d,\"tdd\":%s,\"corr_ppb\":%ld,\"lo_res_hz\":%ld,"
		"\"t0_s\":%.4f,\"n_slots\":%d,\"n_valid\":%d,\"valid_pct\":%.2f,\"sinr_db\":%.2f,"
		"\"y_time_ppb\":%.3f,\"y_rf_ppb\":%.3f,\"delta_rf_time_ppb\":%.3f,\"taus\":[",
		r->ok ? "true" : "false", (unsigned long)r->carrier_khz, r->pci, r->nprb,
		r->ports, r->tdd ? "true" : "false", (long)r->corr_ppb, (long)r->lo_res_hz,
		safe_d(r->t0_step_s), r->n_slots, r->n_valid, (double)r->valid_pct,
		(double)r->mean_sinr_db, safe_d(r->mean_y_time_ppb), safe_d(r->mean_y_rf_ppb),
		safe_d(r->delta_rf_time_ppb));
	for (int i = 0; i < r->n_taus && pos > 0 && pos < max_len; i++) {
		const noclock_tau_pt_t *t = &r->taus[i];
		pos += snprintf(buf + pos, (size_t)(max_len - pos),
			"%s{\"m\":%d,\"tau_s\":%.3f,\"adev\":%.10e,\"hdev\":%.10e,"
			"\"mdev\":%.10e,\"tdev_ns\":%.6f,\"na\":%d,\"nh\":%d,\"nm\":%d}",
			(i > 0) ? "," : "", t->m, safe_d(t->tau_s), safe_d(t->adev),
			safe_d(t->hdev), safe_d(t->mdev), safe_d(t->tdev_ns),
			t->n_adev, t->n_hdev, t->n_mdev);
	}
	if (pos > 0 && pos < max_len) {
		const noclock_kf_res_t *k = &r->kf;
		pos += snprintf(buf + pos, (size_t)(max_len - pos),
			"],\"kf\":{\"ok\":%s,\"n\":%d,\"raw_pk_ns\":%.1f,\"raw_end_ns\":%.1f,"
			"\"innov_rms_ns\":%.3f,\"innov_p95_ns\":%.3f,\"y_start_ppb\":%.3f,"
			"\"y_end_ppb\":%.3f,\"drift_ppb_s\":%.4f,\"drift_h1\":%.4f,\"drift_h2\":%.4f,"
			"\"rf_kf_mean_ppb\":%.3f,\"rf_kf_rms_ppb\":%.3f,\"n_rf\":%d,"
			"\"ho_dur_s\":%.2f,\"ho_raw_end_ns\":%.1f,\"ho_2s_end_ns\":%.1f,"
			"\"ho_2s_rms_ns\":%.2f,\"ho_3s_end_ns\":%.1f,\"ho_3s_rms_ns\":%.2f}}",
			k->ok ? "true" : "false", k->n_used, safe_d(k->raw_wander_peak_ns),
			safe_d(k->raw_wander_end_ns), safe_d(k->innov_rms_ns),
			safe_d(k->innov_p95_ns), safe_d(k->y_start_ppb), safe_d(k->y_end_ppb),
			safe_d(k->drift_ppb_per_s), safe_d(k->drift_first_half_ppb_per_s),
			safe_d(k->drift_second_half_ppb_per_s), safe_d(k->rf_vs_kf_mean_ppb),
			safe_d(k->rf_vs_kf_rms_ppb), k->n_rf_cmp, safe_d(k->holdover_dur_s),
			safe_d(k->holdover_raw_end_ns), safe_d(k->holdover_2state_end_ns),
			safe_d(k->holdover_2state_rms_ns), safe_d(k->holdover_3state_end_ns),
			safe_d(k->holdover_3state_rms_ns));
	}
	return pos;
}

static const char *verdict_str(uint8_t v)
{
	if (v == NOCLOCK_VERDICT_STRATUM1_LOCKED) return "STRATUM1_LOCKED";
	if (v == NOCLOCK_VERDICT_RF_CARRIER_OFFSET) return "RF_CARRIER_OFFSET";
	if (v == NOCLOCK_VERDICT_FRAME_CLOCK_OFFSET) return "FRAME_CLOCK_OFFSET";
	return "INVALID";
}

int noclock_format_forensics_json(const noclock_forensics_t *f, char *buf, int max_len)
{
	if (!f || !buf || max_len < 64) return -1;
	int pos = snprintf(buf, (size_t)max_len,
		"{\"ok\":%s,\"ver\":\"" NOCLOCK_VERSION "\",\"a1\":%d,\"a2\":%d,"
		"\"anchor_drift_ppb_s\":%.4f,\"anchor_span_s\":%.2f,"
		"\"max_lte_frame_err_ppb\":%.3f,\"max_lte_self_err_ppb\":%.3f,\"bands\":[",
		f->ok ? "true" : "false", f->anchor_a1_idx, f->anchor_a2_idx,
		safe_d(f->anchor_drift_ppb_per_s), safe_d(f->anchor_span_s),
		safe_d(f->max_lte_frame_err_ppb), safe_d(f->max_lte_self_err_ppb));
	for (int i = 0; i < f->n_bands && pos > 0 && pos < max_len; i++) {
		const noclock_band_t *b = &f->bands[i];
		pos += snprintf(buf + pos, (size_t)(max_len - pos),
			"%s{\"ok\":%s,\"nr\":%s,\"f_khz\":%lu,\"off_hz\":%.1f,\"pci\":%d,"
			"\"nprb\":%d,\"ports\":%d,\"tdd\":%s,\"corr_ppb\":%ld,\"lo_res_hz\":%ld,"
			"\"t_mid_s\":%.3f,\"n_ok\":%d,\"n_tries\":%d,\"sinr_db\":%.2f,"
			"\"y_time_ppb\":%.3f,\"y_time_se\":%.3f,\"y_rf_ppb\":%.3f,\"y_rf_se\":%.3f,"
			"\"d_self_ppb\":%.3f,\"d_frame_ppb\":%.3f,\"d_rf_ppb\":%.3f,\"verdict\":\"%s\"}",
			(i > 0) ? "," : "", b->ok ? "true" : "false", b->is_nr ? "true" : "false",
			(unsigned long)b->carrier_khz, (double)b->nr_off_hz, b->pci, b->nprb,
			b->ports, b->tdd ? "true" : "false", (long)b->corr_ppb, (long)b->lo_res_hz,
			safe_d(b->t_mid_s), b->n_ok, b->n_tries, (double)b->mean_sinr_db,
			safe_d(b->y_time_ppb), safe_d(b->y_time_se_ppb), safe_d(b->y_rf_ppb),
			safe_d(b->y_rf_se_ppb), safe_d(b->delta_self_ppb),
			safe_d(b->delta_frame_vs_anchor_ppb), safe_d(b->delta_rf_vs_anchor_ppb),
			verdict_str(b->verdict));
	}
	if (pos > 0 && pos < max_len) pos += snprintf(buf + pos, (size_t)(max_len - pos), "]}");
	return pos;
}
