/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "noclock.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void check_nr_attempts(void)
{
	noclock_band_t nr = { .is_nr = true };
	const int received_pci[] = { -1, 156, 501, 156, 1024, 156 };
	const bool accepted[] = { false, true, false, true, false, true };
	for (size_t i = 0; i < sizeof(received_pci) / sizeof(received_pci[0]); i++) {
		assert(noclock_nr_record_attempt(&nr, received_pci[i]) == accepted[i]);
		assert(nr.n_tries == (int)i + 1);
	}
	assert(nr.pci == 156 && nr.n_ok == 3 && nr.n_tries == 6);
}

static void check_json_bounds(void)
{
	char json[4096];
	noclock_dwell_res_t dwell = {
		.ok = true, .mean_sinr_db = NAN, .mean_y_time_ppb = -3000.21, .n_taus = NOCLOCK_MAX_TAUS,
	};
	int result = noclock_format_dwell_json(&dwell, json, (int)sizeof(json));
	assert(result > 0 && result == (int)strlen(json));
	assert(strstr(json, "\"sinr_db\":null") && strstr(json, "\"mdev\":null"));
	assert(noclock_format_dwell_json(&dwell, json, result) < 0);
	assert(noclock_format_dwell_json(&dwell, json, result + 1) == result);
	dwell.n_taus++;
	assert(noclock_format_dwell_json(&dwell, json, (int)sizeof(json)) < 0);

	noclock_forensics_t forensics = { .n_bands = NOCLOCK_MAX_BANDS };
	for (int i = 0; i < NOCLOCK_MAX_BANDS; i++) {
		forensics.bands[i] = (noclock_band_t){
			.ok = true, .carrier_khz = 2120000, .pci = 156, .nprb = 100, .ports = 4,
			.t_mid_s = i + 0.123456789, .mean_sinr_db = 13.123456f,
			.y_time_ppb = -3222.2222222, .y_rf_ppb = -3223.2111111,
			.y_time_se_ppb = 1.000001111, .y_rf_se_ppb = 1.000221111,
		};
	}
	noclock_forensics_finalize(&forensics);
	result = noclock_format_forensics_json(&forensics, json, (int)sizeof(json));
	assert(result > 0 && result == (int)strlen(json));
	assert(noclock_format_forensics_json(&forensics, json, result) < 0);
	assert(noclock_format_forensics_json(&forensics, json, result + 1) == result);
	forensics.n_bands++;
	assert(noclock_format_forensics_json(&forensics, json, (int)sizeof(json)) < 0);
}

int main(void)
{
	check_nr_attempts();
	check_json_bounds();
	puts("PASS NR attempt accounting, matching PCI, JSON nonfinite and output bounds");
}
