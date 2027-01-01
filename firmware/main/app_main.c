/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* NoClock: Standalone bare ESP32-S3 receive-only cellular
 * Clock Discipline, Overlapping ADEV/HDEV/MDEV/TDEV Metrology & Bracketed
 * Multi-Band Base-Station Clock Forensics. */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_sdr/esp_sdr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "noclock.h"
#include "nvs_flash.h"
#include "sdr_os.h"
#include "watcher_trial.h"
#if defined(SDR_ENABLE_TX) && SDR_ENABLE_TX
#include "softsim_gate.h"
#endif

#define APP_FRAME_CYC   2400000ULL
#define APP_DWELL_SLOTS 600
#define APP_SLOT_FR     10U
#define APP_SLOT_S      0.10
#define APP_LEAD_US     50U
#define APP_WAIT_US     8000U
#define APP_BAND_SLOTS  25
#define APP_NR_TRIES    16
#define APP_NR_WANT     8
#define APP_FULL_JSON_SZ 16384

static const uint32_t g_dwell_pref[4] = { 2120000U, 2605000U, 2650000U, 1937500U };
static const uint32_t g_forensics_f[5] = { 2120000U, 1937500U, 2605000U, 2650000U, 2120000U };

typedef struct {
	noclock_ws_t *ws;
	uint32_t     *words;
	int16_t      *iq40;
	double       *bx;
	double       *byrf;
	uint8_t      *bv;
	char         *full_json;
	size_t        full_pos;
} app_ctx_t;

#if defined(SDR_BOARD_WATCHER) && SDR_BOARD_WATCHER
static void jcat(app_ctx_t *ctx, const char *s)
{
	if (!ctx || !ctx->full_json || !s || ctx->full_pos + 1U >= APP_FULL_JSON_SZ) return;
	const size_t rem = APP_FULL_JSON_SZ - ctx->full_pos;
	const int w = snprintf(ctx->full_json + ctx->full_pos, rem, "%s", s);
	if (w > 0) ctx->full_pos += ((size_t)w < rem) ? (size_t)w : (rem - 1U);
}
#endif

static void *psram_calloc(size_t n, size_t sz)
{
	void *p = heap_caps_calloc(n, sz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
	if (!p) p = heap_caps_calloc(n, sz, MALLOC_CAP_8BIT);
	return p;
}

static bool burst_stats(enum esp_sdr_rate rate, int *max_abs_out, float *rms_out)
{
	struct esp_sdr_rx_burst b = { 0 };
	if (esp_sdr_rx_capture_at(rate, 2048U, &b, 0U, 0U, NULL) != 0 ||
	    !b.words || b.count < 256U) return false;
	float si = 0.0f, sq = 0.0f, s2 = 0.0f;
	int max_abs = 0;
	for (size_t k = 0U; k < b.count; k++) {
		const int ii = (int)esp_sdr_rx_i(b.words[k]);
		const int qq = (int)esp_sdr_rx_q(b.words[k]);
		const int ai = (ii < 0) ? -ii : ii, aq = (qq < 0) ? -qq : qq;
		if (ai > max_abs) max_abs = ai;
		if (aq > max_abs) max_abs = aq;
		si += (float)ii; sq += (float)qq; s2 += (float)(ii * ii + qq * qq);
	}
	const float cnt = (float)b.count;
	const float var = (s2 / cnt) - ((si / cnt) * (si / cnt) + (sq / cnt) * (sq / cnt));
	*max_abs_out = max_abs;
	*rms_out = (var > 0.0f) ? sqrtf(var) : 0.0f;
	return true;
}

static int lock_gain(uint32_t f_khz, int lpf, enum esp_sdr_rate rate, int *pll_ret_out)
{
	static const int gains[7] = { 52, 48, 44, 40, 36, 32, 28 };
	if (esp_sdr_rx_set_lpf(lpf) != 0) sdr_console_printf("[NOCLOCK] lpf=%d err\n", lpf);
	const int pll_ret = esp_sdr_set_freq_khz(f_khz);
	if (pll_ret_out) *pll_ret_out = pll_ret;
	for (int i = 0; i < 7; i++) {
		if (esp_sdr_rx_set_gain(gains[i]) != 0) continue;
		int ok_b = 0, good_b = 0;
		for (int n = 0; n < 3; n++) {
			int max_abs = 0;
			float rms = 0.0f;
			if (!burst_stats(rate, &max_abs, &rms)) continue;
			ok_b++;
			if (max_abs < 200 && rms <= 32.0f) good_b++;
		}
		if (ok_b >= 2 && good_b >= 2) return gains[i];
	}
	(void)esp_sdr_rx_set_gain(28);
	return 28;
}

static int capture_span(enum esp_sdr_rate rate, uint64_t at_cyc, uint32_t max_wait_us,
			uint32_t *words_out, uint64_t *t0_out)
{
	struct esp_sdr_rx_span sp = { 0 };
	if (esp_sdr_rx_capture_span_at(rate, ESP_SDR_RX_SPAN_MAX, at_cyc,
				       max_wait_us, NULL, NULL, &sp) != 0) return -1;
	if (sp.count < ESP_SDR_RX_SPAN_MAX) return -1;
	esp_sdr_rx_span_copy(&sp, 0U, ESP_SDR_RX_SPAN_MAX, words_out);
	if (t0_out) *t0_out = sp.t0;
	return 0;
}

static uint64_t advance_cyc(uint64_t base, uint64_t period, uint64_t lead_cyc)
{
	const uint64_t now = sdr_cycles64() + lead_cyc;
	if (base >= now || period == 0ULL) return base;
	return base + ((now - base + period - 1ULL) / period) * period;
}

static void wait_until_near(uint64_t cap_at)
{
	for (int w = 0; w < 30; w++) {
		const int64_t rem = (int64_t)(cap_at - sdr_cycles64());
		if (rem <= 720000LL) return;
		int64_t ms = (rem - 480000LL) / 240000LL;
		if (ms < 1LL) ms = 1LL;
		if (ms > 10LL) ms = 10LL;
		vTaskDelay(pdMS_TO_TICKS((uint32_t)ms));
	}
}

static bool try_mib_confirm(app_ctx_t *ctx, int32_t ppb,
			    novsa_cell_t *cell, uint64_t *sf0_cyc_io)
{
	const uint64_t fcyc = (uint64_t)((int64_t)APP_FRAME_CYC * (1000000000LL + ppb) / 1000000000LL);
	for (int m = 0; m < 4 && !cell->mib_ok; m++) {
		const uint64_t target = advance_cyc(*sf0_cyc_io, fcyc, 480000ULL);
		wait_until_near(target - 12000ULL);
		uint64_t mt0 = 0ULL;
		if (capture_span(ESP_SDR_RATE_16MSPS, target - 12000ULL, APP_WAIT_US, ctx->words, &mt0) == 0) {
			const double sf0_pos = (double)((int64_t)target - (int64_t)mt0) / 15.0;
			if (novsa_decode_mib_16m(ctx->words, (int)ESP_SDR_RX_SPAN_MAX,
						 &ctx->ws->dss_ws.lte_ws, cell, sf0_pos) == 0) {
				*sf0_cyc_io = target;
				return true;
			}
		}
	}
	return cell->mib_ok;
}

static bool lock_lte(app_ctx_t *ctx, uint32_t f_khz, novsa_cell_t *cell_out,
		     uint64_t *sf0_cyc_out, int32_t *ppb_out)
{
	(void)esp_sdr_set_freq_corr_ppb(0);
	const int gain = lock_gain(f_khz, ESP_SDR_RX_LPF_AUTO, ESP_SDR_RATE_16MSPS, NULL);
	float max_pss = 0.0f;
	for (int t = 0; t < 16; t++) {
		uint64_t t0 = 0ULL;
		if (capture_span(ESP_SDR_RATE_16MSPS, 0ULL, 0U, ctx->words, &t0) != 0) continue;
		if (novsa_sync_16m(ctx->words, (int)ESP_SDR_RX_SPAN_MAX,
				   &ctx->ws->dss_ws.lte_ws, cell_out) != 0) {
			if (cell_out->pss_metric > max_pss) max_pss = cell_out->pss_metric;
			vTaskDelay(pdMS_TO_TICKS(2));
			continue;
		}
		int64_t sf_off = llround(cell_out->sf_start_16m * 15.0);
		if (cell_out->sf_idx == 5) sf_off += 1200000LL;
		uint64_t sf0_cyc = (uint64_t)((int64_t)t0 + sf_off);
		const int32_t ppb = -(int32_t)lroundf(cell_out->cfo_hz * 1e6f / (float)f_khz);
		(void)esp_sdr_set_freq_corr_ppb(ppb);
		(void)esp_sdr_set_freq_khz(f_khz);
		vTaskDelay(pdMS_TO_TICKS(2));
		cell_out->cfo_hz = -(float)esp_sdr_get_lo_residual_hz();
		if (try_mib_confirm(ctx, ppb, cell_out, &sf0_cyc)) {
			sdr_console_printf("[NOCLOCK] LOCK f=%lu g=%d pci=%d nprb=%d ports=%d tdd=%d sfn=%d ppb=%ld lo=%ld\n",
					   (unsigned long)f_khz, gain, cell_out->pci, cell_out->nprb,
					   cell_out->ports, cell_out->tdd ? 1 : 0, cell_out->sfn,
					   (long)ppb, (long)esp_sdr_get_lo_residual_hz());
			*sf0_cyc_out = sf0_cyc; *ppb_out = ppb;
			return true;
		}
		(void)esp_sdr_set_freq_corr_ppb(0);
		(void)esp_sdr_set_freq_khz(f_khz);
	}
	sdr_console_printf("[NOCLOCK] NO_LOCK f=%lu g=%d max_pss=%.3f\n",
			   (unsigned long)f_khz, gain, (double)max_pss);
	return false;
}

static float track_cfo(float prior, float measured)
{
	/* A cyclic-prefix-confirmed branch change becomes the next seed immediately. */
	return fabsf(measured - prior) < 500.0f ? 0.6f * prior + 0.4f * measured : measured;
}

static int probe_gain_40m(app_ctx_t *ctx, const novsa_cell_t *cell,
			  uint64_t sf0_cyc, uint64_t fcyc, uint32_t f_khz,
			  int32_t *lo_res_out, float *cfo_init_out)
{
	int pll_ret = 0;
	int gain = lock_gain(f_khz, 12, ESP_SDR_RATE_40MSPS, &pll_ret);
	vTaskDelay(pdMS_TO_TICKS(8));
	const uint64_t lead_cyc = (uint64_t)APP_LEAD_US * 240ULL;
	int32_t lo_res = esp_sdr_get_lo_residual_hz();
	float cfo_est = -(float)lo_res;
	int good = 0;
	for (int p = 0; p < 5; p++) {
		const uint64_t target = advance_cyc(sf0_cyc, fcyc, 720000ULL);
		wait_until_near(target - lead_cyc);
		uint64_t t0 = 0ULL;
		if (capture_span(ESP_SDR_RATE_40MSPS, target - lead_cyc, APP_WAIT_US, ctx->words, &t0) != 0) continue;
		const double lead_40m = (double)((int64_t)target - (int64_t)t0) / 6.0;
		novsa_unpack_words(ctx->words, (int)ESP_SDR_RX_SPAN_MAX, ctx->iq40);
		novsa_cell_t adj = *cell; adj.cfo_hz = cfo_est;
		noclock_lte_obs_t obs;
		if (noclock_lte_obs_40m(ctx->ws, ctx->iq40, (int)ESP_SDR_RX_SPAN_MAX,
					&adj, 0, lead_40m, &obs) == 0 && obs.rf_valid) {
			cfo_est = obs.cfo_hz;
			good++;
		}
	}
	if (good < 3) {
		gain = lock_gain(f_khz, 12, ESP_SDR_RATE_40MSPS, &pll_ret);
		vTaskDelay(pdMS_TO_TICKS(8));
		lo_res = esp_sdr_get_lo_residual_hz();
	}
	if (lo_res_out) *lo_res_out = lo_res;
	if (cfo_init_out) *cfo_init_out = cfo_est;
	return gain;
}

static bool capture_sf0_obs(app_ctx_t *ctx, const novsa_cell_t *adj,
			    uint64_t target, uint64_t *t0_out,
			    noclock_lte_obs_t *obs_out, double *dsp_ms_out)
{
	const uint64_t lead_cyc = (uint64_t)APP_LEAD_US * 240ULL;
	if (target <= sdr_cycles64() + 18000ULL + lead_cyc) {
		vTaskDelay(pdMS_TO_TICKS(1));
		return false;
	}
	wait_until_near(target - lead_cyc);
	if (capture_span(ESP_SDR_RATE_40MSPS, target - lead_cyc, APP_WAIT_US, ctx->words, t0_out) != 0) {
		return false;
	}
	const uint64_t t_dsp0 = sdr_cycles64();
	const double lead_40m = (double)((int64_t)target - (int64_t)(*t0_out)) / 6.0;
	novsa_unpack_words(ctx->words, (int)ESP_SDR_RX_SPAN_MAX, ctx->iq40);
	const int rc = noclock_lte_obs_40m(ctx->ws, ctx->iq40, (int)ESP_SDR_RX_SPAN_MAX,
					   adj, 0, lead_40m, obs_out);
	if (dsp_ms_out) *dsp_ms_out = (double)(sdr_cycles64() - t_dsp0) / 240000.0;
	return (rc == 0);
}

static double update_running_y(const double *xs, const uint8_t *val, int max_k, double fallback)
{
	double st = 0.0, sx = 0.0, stt = 0.0, stx = 0.0;
	int cnt = 0;
	const int lo = (max_k > 60) ? (max_k - 60) : 0;
	for (int i = lo; i <= max_k; i++) {
		if (!val[i]) continue;
		const double t = (double)(i - lo) * APP_SLOT_S;
		st += t; sx += xs[i]; stt += t * t; stx += t * xs[i];
		cnt++;
	}
	const double den = (double)cnt * stt - st * st;
	if (cnt < 10 || fabs(den) < 1e-18) return fallback;
	return ((double)cnt * stx - st * sx) / den;
}

static void emit_dwell_report(app_ctx_t *ctx, uint32_t f_khz, const novsa_cell_t *cell,
			      int32_t ppb, int32_t lo_res, int n_ok, double sinr_sum)
{
	noclock_dwell_res_t res;
	memset(&res, 0, sizeof(res));
	res.carrier_khz = f_khz; res.pci = cell->pci; res.nprb = cell->nprb;
	res.ports = cell->ports; res.tdd = cell->tdd; res.corr_ppb = ppb; res.lo_res_hz = lo_res;
	res.mean_sinr_db = (n_ok > 0) ? (float)(sinr_sum / (double)n_ok) : 0.0f;
	(void)noclock_metro_compute(ctx->ws->x_s, ctx->ws->valid, ctx->ws->y_rf_ppb,
				    ctx->ws->rf_valid, APP_DWELL_SLOTS, APP_SLOT_S, &res);
	char json[4096];
	if (noclock_format_dwell_json(&res, json, (int)sizeof(json)) >= 0) {
		sdr_console_printf("NOCLOCK_DWELL_JSON=%s\n", json);
#if defined(SDR_BOARD_WATCHER) && SDR_BOARD_WATCHER
		jcat(ctx, "\"dwell\":");
		jcat(ctx, json);
#endif
	} else {
		sdr_console_printf("[NOCLOCK] DWELL_JSON_ERROR\n");
	}
}

static void run_dwell_phase(app_ctx_t *ctx)
{
	novsa_cell_t cell; uint64_t sf0_cyc = 0ULL; int32_t ppb = 0, lo_res = 0;
	uint32_t f_khz = 0U; bool locked = false; float cfo_trk = 0.0f;
	for (int i = 0; i < 4 && !locked; i++) {
		if (lock_lte(ctx, g_dwell_pref[i], &cell, &sf0_cyc, &ppb)) {
			f_khz = g_dwell_pref[i]; locked = true;
		}
	}
	if (!locked) { sdr_console_printf("[NOCLOCK] DWELL_NO_LOCK\n"); return; }
	const uint64_t fcyc = (uint64_t)((int64_t)APP_FRAME_CYC * (1000000000LL + ppb) / 1000000000LL);
	const int gain = probe_gain_40m(ctx, &cell, sf0_cyc, fcyc, f_khz, &lo_res, &cfo_trk);
	memset(ctx->ws->valid, 0, sizeof(ctx->ws->valid));
	memset(ctx->ws->rf_valid, 0, sizeof(ctx->ws->rf_valid));
	bool anchored = false; uint64_t t0_ref = 0ULL; int slot0_k = 0, n_ok = 0;
	double sym0_ref = 0.0, sinr_sum = 0.0, dsp_sum = 0.0, y_trk = (double)ppb * 1.0e-9;
	const double y_init = y_trk;
	for (int k = 0; k < APP_DWELL_SLOTS; k++) {
		const uint64_t target = anchored ?
			(t0_ref + (uint64_t)llround(6.0 * sym0_ref +
			 (double)((uint64_t)(k - slot0_k) * APP_SLOT_FR) * 2400000.0 * (1.0 + y_trk))) :
			advance_cyc(sf0_cyc, fcyc, 720000ULL);
		novsa_cell_t adj = cell; adj.cfo_hz = cfo_trk;
		uint64_t t0 = 0ULL; noclock_lte_obs_t obs; double dsp_ms = 0.0;
		if (capture_sf0_obs(ctx, &adj, target, &t0, &obs, &dsp_ms)) {
			if (!anchored) { t0_ref = t0; sym0_ref = obs.sym0_pos_40m; slot0_k = k; anchored = true; }
			const double dt_cyc = (double)((int64_t)(t0 - t0_ref)) + 6.0 * (obs.sym0_pos_40m - sym0_ref);
			const int64_t d_fr = llround(dt_cyc / (2400000.0 * (1.0 + y_init)));
			const int64_t slot = d_fr / (int64_t)APP_SLOT_FR;
			if (slot >= 0 && slot < APP_DWELL_SLOTS && (d_fr % (int64_t)APP_SLOT_FR) == 0) {
				ctx->ws->x_s[slot] = (dt_cyc - 2400000.0 * (double)d_fr) / 240000000.0;
				ctx->ws->valid[slot] = 1U;
				if (obs.rf_valid) {
					ctx->ws->y_rf_ppb[slot] = noclock_y_rf_ppb(f_khz, 0.0, ppb, lo_res, (double)obs.cfo_hz);
					ctx->ws->rf_valid[slot] = 1U;
					cfo_trk = track_cfo(cfo_trk, obs.cfo_hz);
				}
				sinr_sum += (double)obs.rs_sinr_db; dsp_sum += dsp_ms; n_ok++;
				if (n_ok >= 20 && (n_ok % 20) == 0) {
					y_trk = update_running_y(ctx->ws->x_s, ctx->ws->valid, (int)slot, y_trk);
				}
			}
		}
		if (((k + 1) % 100) == 0) {
			const double yrf = noclock_y_rf_ppb(f_khz, 0.0, ppb, lo_res, (double)cfo_trk);
			sdr_console_printf("[NOCLOCK] DWELL k=%d/%d ok=%d g=%d dsp=%.1fms y_trk=%.1f y_rf=%.1f\n",
					   k + 1, APP_DWELL_SLOTS, n_ok, gain,
					   (n_ok > 0) ? (dsp_sum / (double)n_ok) : 0.0, y_trk * 1.0e9, yrf);
		}
	}
	emit_dwell_report(ctx, f_khz, &cell, ppb, lo_res, n_ok, sinr_sum);
}

static void ols_with_se(const double *x_s, const uint8_t *val, int n, double t0_s,
			double *slope_ppb, double *se_ppb)
{
	double st = 0.0, sx = 0.0;
	int cnt = 0;
	for (int k = 0; k < n; k++) {
		if (val[k]) { st += (double)k * t0_s; sx += x_s[k]; cnt++; }
	}
	if (cnt < 3) { *slope_ppb = 0.0; *se_ppb = 0.0; return; }
	const double mt = st / (double)cnt, mx = sx / (double)cnt;
	double sxx = 0.0, sxy = 0.0;
	for (int k = 0; k < n; k++) {
		if (!val[k]) continue;
		const double dt = (double)k * t0_s - mt;
		sxx += dt * dt; sxy += dt * (x_s[k] - mx);
	}
	const double b = (sxx > 1e-18) ? (sxy / sxx) : 0.0;
	double rss = 0.0;
	for (int k = 0; k < n; k++) {
		if (!val[k]) continue;
		const double r = x_s[k] - (mx + b * ((double)k * t0_s - mt));
		rss += r * r;
	}
	*slope_ppb = b * 1.0e9;
	*se_ppb = (sxx > 1e-18) ? (sqrt((rss / (double)(cnt - 2)) / sxx) * 1.0e9) : 0.0;
}

typedef struct {
	uint64_t sf0_cyc;
	uint64_t fcyc;
	int      sfn;
	int32_t  ppb;
	int32_t  lo_res;
} lte_anchor_t;

static void measure_lte_band(app_ctx_t *ctx, uint32_t f_khz, uint64_t t_boot,
			     noclock_band_t *b, lte_anchor_t *anc_out)
{
	memset(b, 0, sizeof(*b)); b->carrier_khz = f_khz;
	novsa_cell_t cell; uint64_t sf0_cyc = 0ULL; int32_t ppb = 0, lo_res = 0; float cfo_trk = 0.0f;
	if (!lock_lte(ctx, f_khz, &cell, &sf0_cyc, &ppb)) return;
	const uint64_t fcyc = (uint64_t)((int64_t)APP_FRAME_CYC * (1000000000LL + ppb) / 1000000000LL);
	(void)probe_gain_40m(ctx, &cell, sf0_cyc, fcyc, f_khz, &lo_res, &cfo_trk);
	b->pci = cell.pci; b->nprb = cell.nprb; b->ports = cell.ports;
	b->tdd = cell.tdd; b->corr_ppb = ppb; b->lo_res_hz = lo_res;
	memset(ctx->bv, 0, APP_BAND_SLOTS);
	bool anchored = false; uint64_t t0_ref = 0ULL, t_end = 0ULL; int slot0_k = 0;
	double sym0_ref = 0.0, sinr_s = 0.0, rf_s = 0.0, rf_s2 = 0.0;
	const double y_init = (double)ppb * 1.0e-9;
	for (int k = 0; k < APP_BAND_SLOTS; k++) {
		const uint64_t target = anchored ?
			(t0_ref + (uint64_t)llround(6.0 * sym0_ref +
			 (double)((uint64_t)(k - slot0_k) * APP_SLOT_FR) * 2400000.0 * (1.0 + y_init))) :
			advance_cyc(sf0_cyc, fcyc, 720000ULL);
		novsa_cell_t adj = cell; adj.cfo_hz = cfo_trk;
		uint64_t t0 = 0ULL; noclock_lte_obs_t obs;
		b->n_tries++;
		if (!capture_sf0_obs(ctx, &adj, target, &t0, &obs, NULL)) continue;
		if (obs.rf_valid) cfo_trk = track_cfo(cfo_trk, obs.cfo_hz);
		if (!anchored) { t0_ref = t0; sym0_ref = obs.sym0_pos_40m; slot0_k = k; anchored = true; }
		if (!obs.rf_valid) continue;
		const double dt_cyc = (double)((int64_t)(t0 - t0_ref)) + 6.0 * (obs.sym0_pos_40m - sym0_ref);
		const int64_t d_fr = llround(dt_cyc / (2400000.0 * (1.0 + y_init)));
		const int64_t slot = d_fr / (int64_t)APP_SLOT_FR;
		if (slot < 0 || slot >= APP_BAND_SLOTS || (d_fr % (int64_t)APP_SLOT_FR) != 0) continue;
		t_end = t0;
		ctx->bx[slot] = (dt_cyc - 2400000.0 * (double)d_fr) / 240000000.0;
		const double yrf = noclock_y_rf_ppb(f_khz, 0.0, ppb, lo_res, (double)obs.cfo_hz);
		ctx->byrf[slot] = yrf; ctx->bv[slot] = 1U;
		sinr_s += (double)obs.rs_sinr_db; rf_s += yrf; rf_s2 += yrf * yrf; b->n_ok++;
	}
	if (anc_out) {
		anc_out->sf0_cyc = sf0_cyc; anc_out->fcyc = fcyc; anc_out->sfn = cell.sfn;
		anc_out->ppb = ppb; anc_out->lo_res = lo_res;
	}
	if (b->n_ok < 12) return;
	b->ok = true;
	b->t_mid_s = (0.5 * ((double)(t0_ref - t_boot) + (double)(t_end - t_boot))) / 240000000.0;
	b->mean_sinr_db = (float)(sinr_s / (double)b->n_ok);
	ols_with_se(ctx->bx, ctx->bv, APP_BAND_SLOTS, APP_SLOT_S, &b->y_time_ppb, &b->y_time_se_ppb);
	b->y_rf_ppb = rf_s / (double)b->n_ok;
	const double var = fmax((rf_s2 / (double)b->n_ok) - b->y_rf_ppb * b->y_rf_ppb, 0.0);
	b->y_rf_se_ppb = sqrt(var / (double)b->n_ok);
	sdr_console_printf("[NOCLOCK] BAND f=%lu ok=%d/%d sinr=%.2f y_t=%.2f y_rf=%.2f d=%.2f\n",
			   (unsigned long)f_khz, b->n_ok, b->n_tries, (double)b->mean_sinr_db,
			   b->y_time_ppb, b->y_rf_ppb, b->y_time_ppb - b->y_rf_ppb);
}

static void measure_nr_band(app_ctx_t *ctx, uint32_t f_khz, float off_hz,
			    const lte_anchor_t *anc, uint64_t t_boot, noclock_band_t *b)
{
	memset(b, 0, sizeof(*b));
	b->is_nr = true; b->carrier_khz = f_khz; b->nr_off_hz = off_hz;
	if (anc->fcyc == 0ULL) return;
	b->corr_ppb = anc->ppb;
	(void)esp_sdr_set_freq_corr_ppb(anc->ppb);
	(void)lock_gain(f_khz, ESP_SDR_RX_LPF_AUTO, ESP_SDR_RATE_16MSPS, NULL);
	const int32_t nr_lo = esp_sdr_get_lo_residual_hz();
	b->lo_res_hz = nr_lo;
	vTaskDelay(pdMS_TO_TICKS(8));
	double rf_s = 0.0, rf_s2 = 0.0, sinr_s = 0.0;
	uint64_t t_first = 0ULL, t_last = 0ULL;
	for (int i = 0; i < APP_NR_TRIES && b->n_ok < APP_NR_WANT; i++) {
		uint64_t target = advance_cyc(anc->sf0_cyc, anc->fcyc, 480000ULL);
		const uint64_t k_fr = (target >= anc->sf0_cyc) ? ((target - anc->sf0_cyc + anc->fcyc / 2ULL) / anc->fcyc) : 0ULL;
		const uint64_t want_odd = (i >= 12 && b->n_ok == 0) ? 1ULL : 0ULL;
		if ((((uint64_t)anc->sfn + k_fr) & 1ULL) != want_odd) target += anc->fcyc;
		const uint64_t cap_at = target - 12000ULL;
		wait_until_near(cap_at);
		uint64_t t0 = 0ULL;
		nodss_nr_vsa_t nr;
		const bool mib_valid =
			capture_span(ESP_SDR_RATE_16MSPS, cap_at, APP_WAIT_US, ctx->words, &t0) == 0 &&
			nodss_nr_vsa_16m(ctx->words, (int)ESP_SDR_RX_SPAN_MAX, off_hz,
			                 f_khz, &ctx->ws->dss_ws, &nr) == 0 && nr.mib_ok &&
			isfinite(nr.cfo_hz) && isfinite(nr.ss_sinr_db);
		if (!noclock_nr_record_attempt(b, mib_valid ? nr.pci : -1)) continue;
		if (b->n_ok == 1) t_first = t0;
		t_last = t0;
		const double yrf = noclock_y_rf_ppb(f_khz, (double)off_hz, anc->ppb, nr_lo, (double)nr.cfo_hz);
		rf_s += yrf; rf_s2 += yrf * yrf; sinr_s += (double)nr.ss_sinr_db;
	}
	if (b->n_ok >= 2) {
		b->ok = true;
		b->t_mid_s = (0.5 * ((double)(t_first - t_boot) + (double)(t_last - t_boot))) / 240000000.0;
		b->mean_sinr_db = (float)(sinr_s / (double)b->n_ok);
		b->y_rf_ppb = rf_s / (double)b->n_ok;
		const double var = fmax((rf_s2 / (double)b->n_ok) - b->y_rf_ppb * b->y_rf_ppb, 0.0);
		b->y_rf_se_ppb = sqrt(var / (double)b->n_ok);
	}
	sdr_console_printf("[NOCLOCK] NR f=%lu ok=%d/%d pci=%d sinr=%.2f y_rf=%.2f\n",
			   (unsigned long)f_khz, b->n_ok, b->n_tries, b->pci,
			   (double)b->mean_sinr_db, b->y_rf_ppb);
}

#if defined(SDR_BOARD_WATCHER) && SDR_BOARD_WATCHER
static void watcher_run_noclock(app_ctx_t *ctx, wt_ctx_t *trial)
{
	jcat(ctx, "{\"v\":\"" NOCLOCK_VERSION "\",\"app\":\"noclock_fw\",");
	run_dwell_phase(ctx);
	noclock_forensics_t foren;
	memset(&foren, 0, sizeof(foren));
	const uint64_t t_boot = sdr_cycles64();
	lte_anchor_t anc;
	memset(&anc, 0, sizeof(anc));
	for (int i = 0; i < 5; i++) {
		if (watcher_trial_deadline_reached(trial)) break;
		lte_anchor_t *nr_anchor = g_forensics_f[i] == g_forensics_f[0] ? &anc : NULL;
		measure_lte_band(ctx, g_forensics_f[i], t_boot, &foren.bands[foren.n_bands++], nr_anchor);
	}
	if (!watcher_trial_deadline_reached(trial)) {
		measure_nr_band(ctx, 2120000U, 450000.0f, &anc, t_boot,
				&foren.bands[foren.n_bands++]);
	}
	noclock_forensics_finalize(&foren);
	char json[4096];
	if (noclock_format_forensics_json(&foren, json, (int)sizeof(json)) >= 0) {
		sdr_console_printf("NOCLOCK_FORENSICS_JSON=%s\n", json);
		jcat(ctx, ",\"forensics\":");
		jcat(ctx, json);
	}
	jcat(ctx, "}\n");
	sdr_console_printf("[NOCLOCK] DONE\n");
	char sum[256];
	(void)snprintf(sum, sizeof(sum),
		       "{\"app\":\"noclock_fw\",\"v\":\"" NOCLOCK_VERSION "\",\"seq\":%lu,\"ok\":true,\"bands\":%d,\"reason\":\"done\"}",
		       (unsigned long)trial->seq, foren.n_bands);
	watcher_trial_finish(trial, "noclock_fw", "noclock", ctx->full_json, sum);
}
#endif

static bool alloc_ctx(app_ctx_t *ctx)
{
	memset(ctx, 0, sizeof(*ctx));
	ctx->ws = (noclock_ws_t *)psram_calloc(1U, sizeof(*ctx->ws));
	ctx->words = (uint32_t *)psram_calloc(ESP_SDR_RX_SPAN_MAX, sizeof(uint32_t));
	ctx->iq40 = (int16_t *)psram_calloc(ESP_SDR_RX_SPAN_MAX * 2U, sizeof(int16_t));
	ctx->bx = (double *)psram_calloc(APP_BAND_SLOTS, sizeof(double));
	ctx->byrf = (double *)psram_calloc(APP_BAND_SLOTS, sizeof(double));
	ctx->bv = (uint8_t *)psram_calloc(APP_BAND_SLOTS, sizeof(uint8_t));
#if defined(SDR_BOARD_WATCHER) && SDR_BOARD_WATCHER
	ctx->full_json = (char *)psram_calloc(APP_FULL_JSON_SZ, sizeof(char));
	if (!ctx->full_json) return false;
#endif
	return ctx->ws && ctx->words && ctx->iq40 && ctx->bx && ctx->byrf && ctx->bv;
}

void app_main(void)
{
#if defined(SDR_ENABLE_TX) && SDR_ENABLE_TX
	softsim_gate_t gate = { 0 };
	printf("[SDR-TX] SoftSIM-gated RX/TX variant enabled (unarmed rc=%d; load 130-hex TLV to arm)\n",
	       softsim_gate_require_tx(&gate));
#endif
#if defined(SDR_BOARD_WATCHER) && SDR_BOARD_WATCHER
	wt_ctx_t trial;
	if (!watcher_trial_preflight(&trial)) return;
#else
	esp_err_t err = nvs_flash_init();
	if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
		(void)nvs_flash_erase();
		(void)nvs_flash_init();
	}
#endif
	sdr_os_init();
	if (esp_sdr_init() != 0) {
		sdr_console_printf("[NOCLOCK] esp_sdr_init failed\n");
#if defined(SDR_BOARD_WATCHER) && SDR_BOARD_WATCHER
		watcher_trial_finish(&trial, "noclock_fw", "noclock", NULL,
				     "{\"app\":\"noclock_fw\",\"ok\":false,\"reason\":\"sdr_init\"}");
#endif
		return;
	}
	app_ctx_t ctx;
	if (!alloc_ctx(&ctx)) {
		sdr_console_printf("[NOCLOCK] OOM\n");
#if defined(SDR_BOARD_WATCHER) && SDR_BOARD_WATCHER
		watcher_trial_finish(&trial, "noclock_fw", "noclock", NULL,
				     "{\"app\":\"noclock_fw\",\"ok\":false,\"reason\":\"oom\"}");
#endif
		return;
	}
	noclock_ws_init(ctx.ws);
	vTaskDelay(pdMS_TO_TICKS(200));
	sdr_console_printf("[NOCLOCK] v" NOCLOCK_VERSION " receive-only cellular clock instrument ready\n");
#if defined(SDR_BOARD_WATCHER) && SDR_BOARD_WATCHER
	watcher_run_noclock(&ctx, &trial);
#else
	run_dwell_phase(&ctx);
	noclock_forensics_t foren;
	memset(&foren, 0, sizeof(foren));
	const uint64_t t_boot = sdr_cycles64();
	lte_anchor_t anc;
	memset(&anc, 0, sizeof(anc));
	for (int i = 0; i < 5; i++) {
		lte_anchor_t *nr_anchor = g_forensics_f[i] == g_forensics_f[0] ? &anc : NULL;
		measure_lte_band(&ctx, g_forensics_f[i], t_boot, &foren.bands[foren.n_bands++], nr_anchor);
	}
	measure_nr_band(&ctx, 2120000U, 450000.0f, &anc, t_boot,
			&foren.bands[foren.n_bands++]);
	noclock_forensics_finalize(&foren);
	char json[4096];
	if (noclock_format_forensics_json(&foren, json, (int)sizeof(json)) >= 0) {
		sdr_console_printf("NOCLOCK_FORENSICS_JSON=%s\n", json);
	} else {
		sdr_console_printf("[NOCLOCK] FORENSICS_JSON_ERROR\n");
	}
	sdr_console_printf("[NOCLOCK] DONE\n");
#endif
}
