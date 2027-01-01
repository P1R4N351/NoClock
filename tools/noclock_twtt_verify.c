/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* NoClock v1.2.0 offline TWTT CSV -> RFC-8259 JSON verifier CLI. */
#include "noclock_twoway.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char TEST_TLV[] =
	"0112080910101000000010"
	"021498000000000000000001"
	"032011111111111111111111111111111111"
	"042022222222222222222222222222222222"
	"050400000000";

static size_t read_probes(FILE *fp, noclock_twtt_probe_t *out, size_t cap)
{
	char line[128];
	size_t n = 0U;
	for (unsigned r = 0U; r < 512U && n < cap && fgets(line, sizeof(line), fp); r++) {
		if (line[0] == '#' || line[0] == 'd' || line[0] == '\n' || line[0] == '\r') continue;
		int dc = 0, ta = 0, hit = 0;
		if (sscanf(line, "%d,%d,%d", &dc, &ta, &hit) == 3) {
			out[n].dither_cyc = dc;
			out[n].ta = (uint16_t)(ta >= 0 ? ta : 0);
			out[n].hit = (uint8_t)(hit ? 1 : 0);
			n++;
		}
	}
	return n;
}

static bool parse_dwells(const char *arg, noclock_dwell_res_t *pre, noclock_dwell_res_t *post,
			 double *bridge_s, double *y_bridge, double *t_pre, double *t_post)
{
	double v[14] = {0};
	if (sscanf(arg, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf",
		   &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6],
		   &v[7], &v[8], &v[9], &v[10], &v[11], &v[12], &v[13]) != 14) {
		return false;
	}
	memset(pre, 0, sizeof(*pre));
	memset(post, 0, sizeof(*post));
	pre->kf.y_end_ppb = v[0];
	pre->mean_y_time_ppb = v[1];
	pre->kf.drift_ppb_per_s = v[2];
	pre->n_taus = 1;
	pre->taus[0].n_mdev = 10;
	pre->taus[0].tdev_ns = v[3];
	pre->taus[0].n_hdev = 10;
	pre->taus[0].hdev = v[4];
	post->kf.y_start_ppb = v[5];
	post->mean_y_time_ppb = v[6];
	post->kf.drift_ppb_per_s = v[7];
	post->n_taus = 1;
	post->taus[0].n_mdev = 10;
	post->taus[0].tdev_ns = v[8];
	post->taus[0].n_hdev = 10;
	post->taus[0].hdev = v[9];
	*bridge_s = v[10];
	*y_bridge = v[11];
	*t_pre = v[12];
	*t_post = v[13];
	return true;
}

int main(int argc, char **argv)
{
	noclock_twtt_probe_t probes[NOCLOCK_TWTT_MAX_PROBES];
	const size_t n = read_probes(stdin, probes, NOCLOCK_TWTT_MAX_PROBES);
	if (n == 0U) {
		fprintf(stderr, "noclock_twtt_verify: no probes\n");
		return 2;
	}
	softsim_gate_t g = {0};
	if (softsim_gate_load_hex(&g, TEST_TLV, sizeof(TEST_TLV) - 1U) != 0) return 3;
	noclock_twtt_fit_t fit;
	const int rc = noclock_twoway_vernier_fit(&g, probes, n, &fit);
	softsim_gate_clear(&g);
	if (rc != 0) return 4;
	noclock_twtt_report_t rep;
	memset(&rep, 0, sizeof(rep));
	rep.ok = fit.ok;
	rep.twtt = fit;
	rep.bridge_s = rep.y_bridge_ppb = rep.delta_y_shock_ppb = NAN;
	rep.delta_mean_y_ppb = rep.delta_drift_ppb_per_s = rep.delta_temp_c = NAN;
	rep.tdev_min_pre_ns = rep.tdev_min_post_ns = NAN;
	rep.hdev_min_pre = rep.hdev_min_post = NAN;
	rep.epoch_unc_stat_ns = fit.prop_delay_se_ns;
	if (argc >= 3 && strcmp(argv[1], "--dwells") == 0) {
		noclock_dwell_res_t pre, post;
		double bs = 0.0, yb = 0.0, tp = 0.0, tq = 0.0;
		if (!parse_dwells(argv[2], &pre, &post, &bs, &yb, &tp, &tq)) return 5;
		if (noclock_twoway_compare_dwells(&pre, &post, &fit, bs, yb, tp, tq, &rep) != 0) return 6;
	}
	char json[2048];
	if (noclock_format_twtt_json(&rep, json, (int)sizeof(json)) <= 0) return 7;
	puts(json);
	return 0;
}
