/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* NoClock: Fast 40 MS/s LTE SF 0/5 high-precision CIR timing & deadband-free
 * 0.5 ms Port-0 CRS CFO estimator (l=0, l=7). Zero heap, 0 B static .data/.bss. */
#include "noclock.h"

#include <math.h>
#include <string.h>

#define NC_TWO_PI  6.28318530717958647692
#define NC_SQRT1_2 0.70710678118654752440f

static double sym_start_30m(int l)
{
	return (l == 7) ? 15520.0 : 160.0;
}

static int crs_fft_bin(int k_log, int nprb)
{
	const int half = 6 * nprb;
	return (k_log < half) ? (NOVSA_NFFT - half + k_log) : (1 + k_log - half);
}

static void crs_gen_p0(int sf, int l, int pci, int nprb,
		       float rr[2 * NOVSA_MAX_PRB], float ri[2 * NOVSA_MAX_PRB],
		       int *v_out)
{
	const int ns = 2 * sf + (l / 7);
	const uint32_t c_init = 1024U * (uint32_t)(7 * (ns + 1) + 1) *
				(uint32_t)(2 * pci + 1) + (uint32_t)(2 * pci + 1);
	uint32_t x1 = 0U, x2 = 0U;
	novsa_gold_init(c_init, &x1, &x2);
	const int skip = 2 * (110 - nprb);
	for (int i = 0; i < skip; i++) (void)novsa_gold_bit(&x1, &x2);
	for (int m = 0; m < 2 * nprb; m++) {
		rr[m] = novsa_gold_bit(&x1, &x2) ? -NC_SQRT1_2 : NC_SQRT1_2;
		ri[m] = novsa_gold_bit(&x1, &x2) ? -NC_SQRT1_2 : NC_SQRT1_2;
	}
	*v_out = pci % 6;
}

static float cp_corr_40m(const int16_t *iq40, int n_samp, int base,
			float *cfo_out)
{
	static const int soff[4] = { 208, 3063, 5917, 8771 };
	static const int cp_l[4] = { 208, 188, 188, 188 };
	const int lag = 2667;
	float sr = 0.0f, si = 0.0f, ex = 0.0f, ey = 0.0f;
	for (int s = 0; s < 4; s++) {
		const int p = base + soff[s];
		for (int i = 1; i <= cp_l[s]; i++) {
			const int a = p - i, b = a + lag;
			if (a < 0 || b >= n_samp) return 0.0f;
			const float ar = (float)iq40[2 * a], ai = (float)iq40[2 * a + 1];
			const float br = (float)iq40[2 * b], bi = (float)iq40[2 * b + 1];
			sr += ar * br + ai * bi;
			si += ai * br - ar * bi;
			ex += ar * ar + ai * ai;
			ey += br * br + bi * bi;
		}
	}
	if (cfo_out) {
		*cfo_out = (float)(-atan2((double)si, (double)sr) * NOVSA_FS_40M /
				   (NC_TWO_PI * (double)lag));
	}
	const float den = sqrtf(ex * ey) + 1e-6f;
	return sqrtf(sr * sr + si * si) / den;
}

static double coarse_sym0_40m(const int16_t *iq40, int n_samp, double lead_40m)
{
	double best_pos = lead_40m;
	float best_m = -1.0f;
	const int nlo = (int)floor(lead_40m) - 120;
	const int nhi = (int)ceil(lead_40m) + 120;
	for (int p = nlo; p <= nhi; p += 16) {
		if (p < 4 || p + 12000 >= n_samp) continue;
		const float m = cp_corr_40m(iq40, n_samp, p, NULL);
		if (m > best_m) { best_m = m; best_pos = (double)p; }
	}
	if (best_m < 0.22f) {
		const int flo = (int)floor(lead_40m) - 800;
		const int fhi = (int)ceil(lead_40m) + 800;
		for (int p = flo; p <= fhi; p += 40) {
			if (p < 4 || p + 12000 >= n_samp) continue;
			const float m = cp_corr_40m(iq40, n_samp, p, NULL);
			if (m > best_m) { best_m = m; best_pos = (double)p; }
		}
	}
	const int rlo = (int)llround(best_pos) - 16;
	const int rhi = (int)llround(best_pos) + 16;
	for (int p = rlo; p <= rhi; p += 4) {
		if (p < 4 || p + 12000 >= n_samp) continue;
		const float m = cp_corr_40m(iq40, n_samp, p, NULL);
		if (m > best_m) { best_m = m; best_pos = (double)p; }
	}
	return best_pos;
}

static void extract_p0_sym_h(novsa_ws_t *ws, const int16_t *iq40, int n_samp,
			     double sym0_40m, const novsa_cell_t *cell,
			     int sf, int l, float cfo_hz, float *hr, float *hi)
{
	const double step = NOVSA_FS_40M / NOVSA_FS_30M;
	novsa_resample_sym_40m(iq40, n_samp, sym0_40m + sym_start_30m(l) * step,
			       cfo_hz, ws, ws->fft_buf);
	novsa_fft_radix2(ws->fft_buf, NOVSA_NFFT, -1);
	float rr[2 * NOVSA_MAX_PRB], ri[2 * NOVSA_MAX_PRB];
	int shift = 0;
	crs_gen_p0(sf, l, cell->pci, cell->nprb, rr, ri, &shift);
	const int n_crs = 2 * cell->nprb;
	for (int m = 0; m < n_crs; m++) {
		const int b = crs_fft_bin(6 * m + shift, cell->nprb);
		const float yr = ws->fft_buf[2 * b], yi = ws->fft_buf[2 * b + 1];
		hr[m] = yr * rr[m] + yi * ri[m];
		hi[m] = yi * rr[m] - yr * ri[m];
	}
}

static float parabolic_peak(const float *e, int n, float *ratio_out)
{
	int pk = 0;
	float pk_e = -1.0f, sum_e = 0.0f;
	for (int i = 0; i < n; i++) {
		sum_e += e[i];
		if (e[i] > pk_e) { pk_e = e[i]; pk = i; }
	}
	const int mask = n - 1;
	const float e0 = e[(pk + mask) & mask];
	const float e2 = e[(pk + 1) & mask];
	const float den = e0 - 2.0f * pk_e + e2;
	float sub = (fabsf(den) > 1e-12f) ? (0.5f * (e0 - e2) / den) : 0.0f;
	if (sub < -0.6f) sub = -0.6f;
	if (sub > 0.6f) sub = 0.6f;
	if (ratio_out) {
		const float avg = (sum_e > 1e-12f) ? (sum_e / (float)n) : 1e-12f;
		*ratio_out = pk_e / avg;
	}
	const float spk = (pk > n / 2) ? (float)(pk - n) : (float)pk;
	return spk + sub;
}

static double fine_timing_pass1(novsa_ws_t *ws, const int16_t *iq40, int n_samp,
				const novsa_cell_t *cell, int sf, double sym0_40m)
{
	float hr[2 * NOVSA_MAX_PRB], hi[2 * NOVSA_MAX_PRB];
	extract_p0_sym_h(ws, iq40, n_samp, sym0_40m, cell, sf, 0, cell->cfo_hz, hr, hi);
	const int n_crs = 2 * cell->nprb;
	memset(ws->scratch, 0, 512U * sizeof(float));
	for (int m = 0; m < n_crs; m++) {
		const float w = 0.5f * (1.0f - cosf((float)(NC_TWO_PI * (double)m / (double)(n_crs - 1))));
		const int db = (m < cell->nprb) ? (256 - cell->nprb + m) : (m - cell->nprb);
		ws->scratch[2 * db] = w * hr[m];
		ws->scratch[2 * db + 1] = w * hi[m];
	}
	novsa_fft_radix2(ws->scratch, 256, 1);
	float e[256];
	for (int i = 0; i < 256; i++) {
		const float re = ws->scratch[2 * i], im = ws->scratch[2 * i + 1];
		e[i] = re * re + im * im;
	}
	const float spk = parabolic_peak(e, 256, NULL);
	const double dt_s = (double)spk / (256.0 * 90000.0);
	return sym0_40m + dt_s * NOVSA_FS_40M;
}

static void extract_2crs(novsa_ws_t *ws, const int16_t *iq40, int n_samp,
			 double sym0_40m, const novsa_cell_t *cell,
			 int sf, float cfo_hz)
{
	extract_p0_sym_h(ws, iq40, n_samp, sym0_40m, cell, sf, 0, cfo_hz,
			 ws->crs_p01_re[0][0], ws->crs_p01_im[0][0]);
	extract_p0_sym_h(ws, iq40, n_samp, sym0_40m, cell, sf, 7, cfo_hz,
			 ws->crs_p01_re[0][1], ws->crs_p01_im[0][1]);
}

static float cfo_step_05ms_2sym(const novsa_ws_t *ws, int nprb, float *coh_out)
{
	const int n_crs = 2 * nprb;
	const float *ar = ws->crs_p01_re[0][0], *ai = ws->crs_p01_im[0][0];
	const float *br = ws->crs_p01_re[0][1], *bi = ws->crs_p01_im[0][1];
	double cr = 0.0, ci = 0.0, ea = 0.0, eb = 0.0;
	for (int m = 0; m < n_crs; m++) {
		const double dar = (double)ar[m], dai = (double)ai[m];
		const double dbr = (double)br[m], dbi = (double)bi[m];
		cr += dbr * dar + dbi * dai;
		ci += dbi * dar - dbr * dai;
		ea += dar * dar + dai * dai;
		eb += dbr * dbr + dbi * dbi;
	}
	const double pn = sqrt(ea * eb);
	const float coh = (pn > 1e-12) ? (float)(sqrt(cr * cr + ci * ci) / pn) : 0.0f;
	if (coh_out) *coh_out = coh;
	if (coh < 0.35f) return 0.0f;
	return (float)(atan2(ci, cr) / (NC_TWO_PI * 0.0005));
}

/* The 0.5 ms CRS phase repeats every 2 kHz. Use cyclic-prefix phase to
 * select that branch over the receiver's bounded residual capture range. */
static bool resolve_lte_cfo(float prior, float step, float cp_cfo, float *estimated)
{
	const float crs_cfo = prior + step;
	const float unwrapped = crs_cfo + 2000.0f * roundf((cp_cfo - crs_cfo) / 2000.0f);
	if (fabsf(unwrapped - cp_cfo) > 450.0f || fabsf(unwrapped) > 6500.0f) return false;
	*estimated = unwrapped;
	return true;
}

static float compute_crs_sinr_db(const novsa_ws_t *ws, int nprb)
{
	const int n_crs = 2 * nprb;
	double sig_sum = 0.0, d2_sum = 0.0;
	for (int s = 0; s < 2; s++) {
		const float *hr = ws->crs_p01_re[0][s], *hi = ws->crs_p01_im[0][s];
		for (int m = 0; m < n_crs; m++) {
			sig_sum += (double)hr[m] * (double)hr[m] + (double)hi[m] * (double)hi[m];
		}
		for (int m = 1; m + 1 < n_crs; m++) {
			const double dr = (double)hr[m + 1] - 2.0 * (double)hr[m] + (double)hr[m - 1];
			const double di = (double)hi[m + 1] - 2.0 * (double)hi[m] + (double)hi[m - 1];
			d2_sum += dr * dr + di * di;
		}
	}
	const double pwr = sig_sum / (double)(2 * n_crs);
	const double sig2 = fmax(d2_sum / (double)(6 * 2 * (n_crs - 2)), 1e-12);
	return (float)(10.0 * log10(fmax(pwr, 1e-12) / sig2));
}

static double fine_timing_cir_2048(noclock_ws_t *ws, int nprb, double sym0_ref,
				   float df_rem_hz, float *peak_ratio_out)
{
	novsa_ws_t *lw = &ws->dss_ws.lte_ws;
	const int n_crs = 2 * nprb;
	const double phi = -NC_TWO_PI * (double)df_rem_hz * 0.0005;
	const float cp = (float)cos(phi), sp = (float)sin(phi);
	const float *h0r = lw->crs_p01_re[0][0], *h0i = lw->crs_p01_im[0][0];
	const float *h7r = lw->crs_p01_re[0][1], *h7i = lw->crs_p01_im[0][1];
	memset(lw->scratch, 0, (size_t)(2 * NOCLOCK_CIR_NFFT) * sizeof(float));
	for (int m = 0; m < n_crs; m++) {
		const float w = 0.5f * (1.0f - cosf((float)(NC_TWO_PI * (double)m / (double)(n_crs - 1))));
		const float r7 = h7r[m] * cp - h7i[m] * sp;
		const float i7 = h7r[m] * sp + h7i[m] * cp;
		const int db = (m < nprb) ? (NOCLOCK_CIR_NFFT - nprb + m) : (m - nprb);
		lw->scratch[2 * db] = w * (h0r[m] + r7);
		lw->scratch[2 * db + 1] = w * (h0i[m] + i7);
	}
	novsa_fft_radix2(lw->scratch, NOCLOCK_CIR_NFFT, 1);
	for (int i = 0; i < NOCLOCK_CIR_NFFT; i++) {
		const float re = lw->scratch[2 * i], im = lw->scratch[2 * i + 1];
		ws->cir_acc[i] = re * re + im * im;
	}
	const float spk = parabolic_peak(ws->cir_acc, NOCLOCK_CIR_NFFT, peak_ratio_out);
	const double dt_s = (double)spk / ((double)NOCLOCK_CIR_NFFT * 90000.0);
	return sym0_ref + dt_s * NOVSA_FS_40M;
}

void noclock_ws_init(noclock_ws_t *ws)
{
	if (!ws) return;
	memset(ws, 0, sizeof(*ws));
	nodss_ws_init(&ws->dss_ws);
	ws->ready = true;
}

double noclock_y_rf_ppb(uint32_t carrier_khz, double offset_hz,
			int32_t corr_ppb, int32_t lo_res_hz, double cfo_hz)
{
	const double f_want = (double)carrier_khz * 1000.0 + offset_hz;
	if (f_want <= 0.0) return 0.0;
	return (double)corr_ppb - ((cfo_hz + (double)lo_res_hz) * 1.0e9 / f_want);
}

int noclock_lte_obs_40m(noclock_ws_t *ws, const int16_t *iq40, int n_samp,
			const novsa_cell_t *cell, int sf, double lead_40m,
			noclock_lte_obs_t *out)
{
	if (!ws || !iq40 || !cell || !out || !novsa_valid_nprb(cell->nprb)) return -1;
	if (cell->pci < 0 || cell->pci > 503 || sf < 0 || sf > 9 || n_samp < 42000) return -1;
	if (!ws->ready) noclock_ws_init(ws);
	memset(out, 0, sizeof(*out));
	out->sf = sf;
	out->nprb = cell->nprb;
	novsa_ws_t *lw = &ws->dss_ws.lte_ws;
	if (!isfinite(lead_40m) || lead_40m < 0.0 || lead_40m >= (double)(n_samp - 12000) ||
	    !isfinite(cell->cfo_hz) || fabsf(cell->cfo_hz) > 6500.0f) return -1;
	const double coarse = coarse_sym0_40m(iq40, n_samp, lead_40m);
	const double sym0_p1 = fine_timing_pass1(lw, iq40, n_samp, cell, sf, coarse);
	float cfo = cell->cfo_hz, coh = 0.0f, df_rem = 0.0f, cp_cfo = 0.0f;
	const float cp_coh = cp_corr_40m(iq40, n_samp, (int)coarse, &cp_cfo);
	extract_2crs(lw, iq40, n_samp, sym0_p1, cell, sf, cfo);
	float step = cfo_step_05ms_2sym(lw, cell->nprb, &coh);
	float candidate = 0.0f;
	if (coh >= 0.50f) df_rem = step;
	bool rf_valid = coh >= 0.50f && cp_coh >= 0.22f &&
			resolve_lte_cfo(cfo, step, cp_cfo, &candidate);
	if (rf_valid && fabsf(candidate - cfo) > 40.0f) {
		extract_2crs(lw, iq40, n_samp, sym0_p1, cell, sf, candidate);
		step = cfo_step_05ms_2sym(lw, cell->nprb, &coh);
		df_rem = (coh >= 0.50f) ? step : 0.0f;
		rf_valid = coh >= 0.50f && fabsf(step) <= 300.0f &&
			   fabsf(candidate + step - cp_cfo) <= 450.0f;
		candidate += step;
	}
	float pk_ratio = 0.0f;
	const double sym0_fine = fine_timing_cir_2048(ws, cell->nprb, sym0_p1, df_rem, &pk_ratio);
	const float sinr_db = compute_crs_sinr_db(lw, cell->nprb);
	out->sym0_pos_40m = sym0_fine;
	out->cfo_hz = NAN;
	out->rs_sinr_db = sinr_db;
	out->crs_coh = coh;
	out->cir_peak_ratio = pk_ratio;
	out->ok = (sinr_db >= 10.0f && coh >= 0.50f &&
		   fabs(sym0_fine - lead_40m) < 1600.0 && isfinite(sym0_fine));
	out->rf_valid = out->ok && rf_valid && fabsf(candidate) <= 6500.0f;
	if (out->rf_valid) out->cfo_hz = candidate;
	return out->ok ? 0 : -2;
}
