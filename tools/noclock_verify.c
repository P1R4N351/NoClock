/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* NoClock: Host verification CLI for independent NumPy cross-validation. */
#include "noclock.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int cmd_obs(int argc, char **argv)
{
	if (argc < 9) return 2;
	const char *path = argv[2];
	novsa_cell_t cell;
	memset(&cell, 0, sizeof(cell));
	cell.ok = true;
	cell.pci = atoi(argv[3]);
	cell.nprb = atoi(argv[4]);
	cell.ports = atoi(argv[5]);
	const int sf = atoi(argv[6]);
	const double lead = atof(argv[7]);
	cell.cfo_hz = (float)atof(argv[8]);
	FILE *fp = fopen(path, "rb");
	if (!fp) return 3;
	const size_t n_iq = (size_t)NOVSA_SPAN_40M * 2U;
	int16_t *iq40 = (int16_t *)calloc(n_iq, sizeof(int16_t));
	noclock_ws_t *ws = (noclock_ws_t *)calloc(1U, sizeof(*ws));
	if (!iq40 || !ws) { free(iq40); free(ws); (void)fclose(fp); return 3; }
	const size_t got = fread(iq40, sizeof(int16_t), n_iq, fp);
	(void)fclose(fp);
	if (got < 84000U) { free(iq40); free(ws); return 4; }
	noclock_ws_init(ws);
	noclock_lte_obs_t obs = { 0 };
	(void)noclock_lte_obs_40m(ws, iq40, (int)(got / 2U), &cell, sf, lead, &obs);
	char cfo_text[32] = "null";
	if (obs.rf_valid) (void)snprintf(cfo_text, sizeof(cfo_text), "%.4f", (double)obs.cfo_hz);
	printf("{\"ok\":%s,\"rf_valid\":%s,\"sym0_pos_40m\":%.6f,\"cfo_hz\":%s,"
	       "\"rs_sinr_db\":%.3f,\"crs_coh\":%.5f,\"cir_peak_ratio\":%.2f}\n",
	       obs.ok ? "true" : "false", obs.rf_valid ? "true" : "false",
	       obs.sym0_pos_40m, cfo_text, (double)obs.rs_sinr_db,
	       (double)obs.crs_coh, (double)obs.cir_peak_ratio);
	free(iq40);
	free(ws);
	return 0;
}

static int cmd_metro(int argc, char **argv)
{
	if (argc < 4) return 2;
	FILE *fp = fopen(argv[2], "r");
	if (!fp) return 3;
	const double t0_s = atof(argv[3]);
	noclock_ws_t *ws = (noclock_ws_t *)calloc(1U, sizeof(*ws));
	if (!ws) { (void)fclose(fp); return 3; }
	char line[256];
	int n_slots = 0;
	for (int r = 0; r < NOCLOCK_MAX_PTS && fgets(line, (int)sizeof(line), fp); r++) {
		int k = 0, v = 0, rv = 0;
		double xs = 0.0, yrf = 0.0;
		if (sscanf(line, "%d %d %lf %d %lf", &k, &v, &xs, &rv, &yrf) == 5 &&
		    k >= 0 && k < NOCLOCK_MAX_PTS) {
			ws->valid[k] = (uint8_t)(v ? 1 : 0);
			ws->x_s[k] = xs;
			ws->rf_valid[k] = (uint8_t)(rv ? 1 : 0);
			ws->y_rf_ppb[k] = yrf;
			if (k + 1 > n_slots) n_slots = k + 1;
		}
	}
	(void)fclose(fp);
	noclock_dwell_res_t res;
	memset(&res, 0, sizeof(res));
	(void)noclock_metro_compute(ws->x_s, ws->valid, ws->y_rf_ppb, ws->rf_valid,
				    n_slots, t0_s, &res);
	char json[4096];
	const int result = noclock_format_dwell_json(&res, json, (int)sizeof(json));
	free(ws);
	if (result < 0) return 5;
	puts(json);
	return 0;
}

static int cmd_forensics(int argc, char **argv)
{
	if (argc < 3) return 2;
	FILE *fp = fopen(argv[2], "r");
	if (!fp) return 3;
	noclock_forensics_t f;
	memset(&f, 0, sizeof(f));
	char line[256];
	for (int i = 0; i < NOCLOCK_MAX_BANDS && fgets(line, (int)sizeof(line), fp); i++) {
		noclock_band_t *b = &f.bands[f.n_bands];
		int ok = 0, is_nr = 0, tdd = 0;
		unsigned long f_khz = 0UL;
		long corr = 0L, lo_res = 0L;
		double off_hz = 0.0, sinr = 0.0;
		if (sscanf(line, "%d %d %lu %lf %d %d %d %d %ld %ld %lf %d %d %lf %lf %lf %lf %lf",
			   &ok, &is_nr, &f_khz, &off_hz, &b->pci, &b->nprb, &b->ports, &tdd,
			   &corr, &lo_res, &b->t_mid_s, &b->n_ok, &b->n_tries, &sinr,
			   &b->y_time_ppb, &b->y_time_se_ppb, &b->y_rf_ppb, &b->y_rf_se_ppb) == 18) {
			b->ok = (ok != 0);
			b->is_nr = (is_nr != 0);
			b->carrier_khz = (uint32_t)f_khz;
			b->nr_off_hz = (float)off_hz;
			b->tdd = (tdd != 0);
			b->corr_ppb = (int32_t)corr;
			b->lo_res_hz = (int32_t)lo_res;
			b->mean_sinr_db = (float)sinr;
			f.n_bands++;
		}
	}
	(void)fclose(fp);
	noclock_forensics_finalize(&f);
	char json[4096];
	if (noclock_format_forensics_json(&f, json, (int)sizeof(json)) < 0) return 5;
	puts(json);
	return 0;
}

int main(int argc, char **argv)
{
	if (argc < 2) return 2;
	if (strcmp(argv[1], "--obs") == 0) return cmd_obs(argc, argv);
	if (strcmp(argv[1], "--metro") == 0) return cmd_metro(argc, argv);
	if (strcmp(argv[1], "--forensics") == 0) return cmd_forensics(argc, argv);
	return 2;
}
