/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* NoClock: Overlapping ADEV/HDEV/MDEV/TDEV metrology, 3-state Joseph-form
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
			if (nv < m) pt->n_mdev_partial++;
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
			if (y_rf && rf_valid && rf_valid[k] && isfinite(y_rf[k])) {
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
	if (!x_s || !valid || !res || n_slots < 16 || n_slots > NOCLOCK_MAX_PTS || !isfinite(t0_s) || t0_s <= 0.0) {
		return -1;
	}
	res->t0_step_s = t0_s;
	res->n_slots = n_slots;
	int n_valid = 0, n_rf = 0;
	double rf_sum = 0.0;
	for (int k = 0; k < n_slots; k++) {
		if (valid[k]) n_valid++;
		if (y_rf_ppb && rf_valid && rf_valid[k] && isfinite(y_rf_ppb[k])) { rf_sum += y_rf_ppb[k]; n_rf++; }
	}
	res->n_valid = n_valid;
	res->n_rf_valid = n_rf;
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

bool noclock_nr_record_attempt(noclock_band_t *band, int mib_pci)
{
	band->n_tries++;
	if (mib_pci < 0 || mib_pci > 1007) return false;
	if (band->n_ok == 0) band->pci = mib_pci;
	if (band->pci != mib_pci) return false;
	band->n_ok++;
	return true;
}

static bool usable_lte_anchor(const noclock_band_t *band)
{
	return band->ok && !band->is_nr && isfinite(band->t_mid_s) &&
	       isfinite(band->y_time_ppb) && band->pci >= 0 && band->pci <= 503;
}

static bool same_lte_cell(const noclock_band_t *a, const noclock_band_t *b)
{
	return a->carrier_khz == b->carrier_khz && a->pci == b->pci &&
	       a->nprb == b->nprb && a->ports == b->ports && a->tdd == b->tdd;
}

static void select_lte_bracket(noclock_forensics_t *f)
{
	for (int i = 0; i < f->n_bands; i++) {
		if (usable_lte_anchor(&f->bands[i])) {
			f->anchor_a1_idx = i;
			break;
		}
	}
	if (f->anchor_a1_idx < 0) return;
	const noclock_band_t *a1 = &f->bands[f->anchor_a1_idx];
	for (int i = f->n_bands - 1; i > f->anchor_a1_idx; i--) {
		const noclock_band_t *a2 = &f->bands[i];
		if (usable_lte_anchor(a2) && same_lte_cell(a1, a2) && a2->t_mid_s - a1->t_mid_s > 0.1) {
			f->anchor_a2_idx = i;
			f->anchor_span_s = a2->t_mid_s - a1->t_mid_s;
			f->anchor_drift_ppb_per_s = (a2->y_time_ppb - a1->y_time_ppb) / f->anchor_span_s;
			return;
		}
	}
}

static void classify_band(noclock_band_t *band, const noclock_forensics_t *f)
{
	band->reference_extrapolated = false;
	band->delta_self_ppb = NAN;
	band->delta_frame_vs_anchor_ppb = NAN;
	band->delta_rf_vs_anchor_ppb = NAN;
	band->verdict = NOCLOCK_VERDICT_INVALID;
	if (!band->ok || !isfinite(band->t_mid_s) || !isfinite(band->y_rf_ppb) ||
	    (!band->is_nr && !isfinite(band->y_time_ppb))) return;
	if (!band->is_nr) band->delta_self_ppb = band->y_time_ppb - band->y_rf_ppb;
	if (!f->ok) {
		band->verdict = NOCLOCK_VERDICT_UNBRACKETED;
		return;
	}
	const noclock_band_t *a1 = &f->bands[f->anchor_a1_idx];
	const noclock_band_t *a2 = &f->bands[f->anchor_a2_idx];
	const double y_ref = a1->y_time_ppb + f->anchor_drift_ppb_per_s * (band->t_mid_s - a1->t_mid_s);
	band->reference_extrapolated = band->t_mid_s < a1->t_mid_s || band->t_mid_s > a2->t_mid_s;
	band->delta_rf_vs_anchor_ppb = y_ref - band->y_rf_ppb;
	if (!band->is_nr) band->delta_frame_vs_anchor_ppb = y_ref - band->y_time_ppb;
	if (fabs(band->delta_frame_vs_anchor_ppb) > 50.0) {
		band->verdict = NOCLOCK_VERDICT_FRAME_CLOCK_OFFSET;
	} else if (fabs(band->delta_rf_vs_anchor_ppb) > 80.0 || fabs(band->delta_self_ppb) > 80.0) {
		band->verdict = NOCLOCK_VERDICT_RF_CARRIER_OFFSET;
	} else {
		band->verdict = NOCLOCK_VERDICT_RELATIVE_COHERENT;
	}
}

void noclock_forensics_finalize(noclock_forensics_t *f)
{
	if (!f) return;
	f->ok = false;
	f->anchor_a1_idx = -1;
	f->anchor_a2_idx = -1;
	f->anchor_span_s = NAN;
	f->anchor_drift_ppb_per_s = NAN;
	f->max_lte_frame_err_ppb = NAN;
	f->max_lte_self_err_ppb = NAN;
	if (f->n_bands <= 0 || f->n_bands > NOCLOCK_MAX_BANDS) return;

	select_lte_bracket(f);
	f->ok = f->anchor_a2_idx >= 0;
	for (int i = 0; i < f->n_bands; i++) {
		noclock_band_t *band = &f->bands[i];
		classify_band(band, f);
		if (band->is_nr || band->verdict == NOCLOCK_VERDICT_INVALID) continue;
		f->max_lte_frame_err_ppb = fmax(f->max_lte_frame_err_ppb, fabs(band->delta_frame_vs_anchor_ppb));
		f->max_lte_self_err_ppb = fmax(f->max_lte_self_err_ppb, fabs(band->delta_self_ppb));
	}
}

/* Enough for every finite double rendered in %.11g, including sign and exponent. */
static const char *json_number(double value, char text[32])
{
	if (!isfinite(value)) return "null";
	(void)snprintf(text, 32, "%.11g", value);
	return text;
}

static int format_tau_json(const noclock_tau_pt_t *t, bool comma, char *buf, int limit)
{
	char n[5][32];
	return snprintf(buf, (size_t)limit,
		"%s{\"m\":%d,\"tau_s\":%s,\"adev\":%s,\"hdev\":%s,"
		"\"mdev\":%s,\"tdev_ns\":%s,\"na\":%d,\"nh\":%d,\"nm\":%d,\"nm_partial\":%d}",
		comma ? "," : "", t->m, json_number(t->tau_s, n[0]),
		json_number(t->n_adev >= 2 ? t->adev : NAN, n[1]),
		json_number(t->n_hdev >= 2 ? t->hdev : NAN, n[2]),
		json_number(t->n_mdev >= 2 ? t->mdev : NAN, n[3]),
		json_number(t->n_mdev >= 2 ? t->tdev_ns : NAN, n[4]),
		t->n_adev, t->n_hdev, t->n_mdev, t->n_mdev_partial);
}

static int format_kf_json(const noclock_kf_res_t *k, char *buf, int limit)
{
	char n[17][32];
	const bool holdover = k->holdover_dur_s > 0.0;
	return snprintf(buf, (size_t)limit,
		"],\"kf\":{\"ok\":%s,\"n\":%d,\"raw_pk_ns\":%s,\"raw_end_ns\":%s,"
		"\"innov_rms_ns\":%s,\"innov_p95_ns\":%s,\"y_start_ppb\":%s,\"y_end_ppb\":%s,"
		"\"drift_ppb_s\":%s,\"drift_h1\":%s,\"drift_h2\":%s,\"rf_kf_mean_ppb\":%s,"
		"\"rf_kf_rms_ppb\":%s,\"n_rf\":%d,\"ho_dur_s\":%s,\"ho_raw_end_ns\":%s,"
		"\"ho_2s_end_ns\":%s,\"ho_2s_rms_ns\":%s,\"ho_3s_end_ns\":%s,\"ho_3s_rms_ns\":%s}}",
		k->ok ? "true" : "false", k->n_used,
		json_number(k->ok ? k->raw_wander_peak_ns : NAN, n[0]),
		json_number(k->ok ? k->raw_wander_end_ns : NAN, n[1]),
		json_number(k->ok ? k->innov_rms_ns : NAN, n[2]),
		json_number(k->ok ? k->innov_p95_ns : NAN, n[3]),
		json_number(k->ok ? k->y_start_ppb : NAN, n[4]),
		json_number(k->ok ? k->y_end_ppb : NAN, n[5]),
		json_number(k->ok ? k->drift_ppb_per_s : NAN, n[6]),
		json_number(k->ok ? k->drift_first_half_ppb_per_s : NAN, n[7]),
		json_number(k->ok ? k->drift_second_half_ppb_per_s : NAN, n[8]),
		json_number(k->n_rf_cmp > 0 ? k->rf_vs_kf_mean_ppb : NAN, n[9]),
		json_number(k->n_rf_cmp > 0 ? k->rf_vs_kf_rms_ppb : NAN, n[10]), k->n_rf_cmp,
		json_number(holdover ? k->holdover_dur_s : NAN, n[11]),
		json_number(holdover ? k->holdover_raw_end_ns : NAN, n[12]),
		json_number(holdover ? k->holdover_2state_end_ns : NAN, n[13]),
		json_number(holdover ? k->holdover_2state_rms_ns : NAN, n[14]),
		json_number(holdover ? k->holdover_3state_end_ns : NAN, n[15]),
		json_number(holdover ? k->holdover_3state_rms_ns : NAN, n[16]));
}

int noclock_format_dwell_json(const noclock_dwell_res_t *r, char *buf, int max_len)
{
	if (!r || !buf || max_len < 64 || r->n_taus < 0 || r->n_taus > NOCLOCK_MAX_TAUS) return -1;
	char n[6][32];
	int pos = snprintf(buf, (size_t)max_len,
		"{\"ok\":%s,\"ver\":\"" NOCLOCK_VERSION "\",\"f_khz\":%lu,\"pci\":%d,\"nprb\":%d,"
		"\"ports\":%d,\"tdd\":%s,\"corr_ppb\":%ld,\"lo_res_hz\":%ld,\"t0_s\":%s,"
		"\"n_slots\":%d,\"n_valid\":%d,\"n_rf_valid\":%d,\"valid_pct\":%s,\"sinr_db\":%s,"
		"\"y_time_ppb\":%s,\"y_rf_ppb\":%s,\"delta_rf_time_ppb\":%s,"
		"\"mdev_method\":\"masked_80pct\",\"taus\":[",
		r->ok ? "true" : "false", (unsigned long)r->carrier_khz, r->pci, r->nprb,
		r->ports, r->tdd ? "true" : "false", (long)r->corr_ppb, (long)r->lo_res_hz,
		json_number(r->t0_step_s, n[0]), r->n_slots, r->n_valid, r->n_rf_valid,
		json_number((double)r->valid_pct, n[1]), json_number((double)r->mean_sinr_db, n[2]),
		json_number(r->ok ? r->mean_y_time_ppb : NAN, n[3]),
		json_number(r->n_rf_valid > 0 ? r->mean_y_rf_ppb : NAN, n[4]),
		json_number(r->ok && r->n_rf_valid > 0 ? r->delta_rf_time_ppb : NAN, n[5]));
	for (int i = 0; i < r->n_taus && pos >= 0 && pos < max_len; i++) {
		int count = format_tau_json(&r->taus[i], i > 0, buf + pos, max_len - pos);
		if (count < 0) return -1;
		pos += count;
	}
	if (pos < 0 || pos >= max_len) return -1;
	const int tail = format_kf_json(&r->kf, buf + pos, max_len - pos);
	return tail >= 0 && tail < max_len - pos ? pos + tail : -1;
}

static const char *verdict_str(uint8_t v)
{
	if (v == NOCLOCK_VERDICT_RELATIVE_COHERENT) return "RELATIVE_COHERENT";
	if (v == NOCLOCK_VERDICT_RF_CARRIER_OFFSET) return "RF_CARRIER_OFFSET";
	if (v == NOCLOCK_VERDICT_FRAME_CLOCK_OFFSET) return "FRAME_CLOCK_OFFSET";
	if (v == NOCLOCK_VERDICT_UNBRACKETED) return "UNBRACKETED";
	return "INVALID";
}

static int format_band_json(const noclock_band_t *b, bool comma, char *buf, int limit)
{
	char n[10][32];
	const char *reference = "unavailable";
	if (b->verdict != NOCLOCK_VERDICT_INVALID && b->verdict != NOCLOCK_VERDICT_UNBRACKETED) {
		reference = b->reference_extrapolated ? "extrapolated" : "bracketed";
	}
	return snprintf(buf, (size_t)limit,
		"%s{\"ok\":%s,\"nr\":%s,\"f_khz\":%lu,\"off_hz\":%s,\"pci\":%d,"
		"\"nprb\":%d,\"ports\":%d,\"tdd\":%s,\"corr_ppb\":%ld,\"lo_res_hz\":%ld,"
		"\"t_mid_s\":%s,\"n_ok\":%d,\"n_tries\":%d,\"sinr_db\":%s,"
		"\"y_time_ppb\":%s,\"y_time_se\":%s,\"y_rf_ppb\":%s,\"y_rf_se\":%s,"
		"\"d_self_ppb\":%s,\"d_frame_ppb\":%s,\"d_rf_ppb\":%s,"
		"\"reference\":\"%s\",\"verdict\":\"%s\"}",
		comma ? "," : "", b->ok ? "true" : "false", b->is_nr ? "true" : "false",
		(unsigned long)b->carrier_khz, json_number((double)b->nr_off_hz, n[0]),
		b->pci, b->nprb, b->ports, b->tdd ? "true" : "false", (long)b->corr_ppb, (long)b->lo_res_hz,
		json_number(b->ok ? b->t_mid_s : NAN, n[1]), b->n_ok, b->n_tries,
		json_number(b->ok ? (double)b->mean_sinr_db : NAN, n[2]),
		json_number(b->ok && !b->is_nr ? b->y_time_ppb : NAN, n[3]),
		json_number(b->ok && !b->is_nr ? b->y_time_se_ppb : NAN, n[4]),
		json_number(b->ok ? b->y_rf_ppb : NAN, n[5]), json_number(b->ok ? b->y_rf_se_ppb : NAN, n[6]),
		json_number(b->delta_self_ppb, n[7]), json_number(b->delta_frame_vs_anchor_ppb, n[8]),
		json_number(b->delta_rf_vs_anchor_ppb, n[9]), reference, verdict_str(b->verdict));
}

int noclock_format_forensics_json(const noclock_forensics_t *f, char *buf, int max_len)
{
	if (!f || !buf || max_len < 64 || f->n_bands < 0 || f->n_bands > NOCLOCK_MAX_BANDS) return -1;
	char n[4][32];
	int pos = snprintf(buf, (size_t)max_len,
		"{\"ok\":%s,\"ver\":\"" NOCLOCK_VERSION "\",\"a1\":%d,\"a2\":%d,"
		"\"anchor_drift_ppb_s\":%s,\"anchor_span_s\":%s,"
		"\"max_lte_frame_err_ppb\":%s,\"max_lte_self_err_ppb\":%s,\"bands\":[",
		f->ok ? "true" : "false", f->anchor_a1_idx, f->anchor_a2_idx,
		json_number(f->anchor_drift_ppb_per_s, n[0]), json_number(f->anchor_span_s, n[1]),
		json_number(f->max_lte_frame_err_ppb, n[2]), json_number(f->max_lte_self_err_ppb, n[3]));
	for (int i = 0; i < f->n_bands && pos >= 0 && pos < max_len; i++) {
		int count = format_band_json(&f->bands[i], i > 0, buf + pos, max_len - pos);
		if (count < 0) return -1;
		pos += count;
	}
	if (pos < 0 || max_len - pos <= 2) return -1;
	memcpy(buf + pos, "]}", 3);
	return pos + 2;
}
