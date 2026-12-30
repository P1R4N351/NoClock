/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* NoClock v1.1.0: opt-in SoftSIM-gated two-way LTE TA + crystal drift calibration. */
#ifndef NOCLOCK_TWOWAY_H_
#define NOCLOCK_TWOWAY_H_

#include <stdint.h>
#include "softsim_gate.h"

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

int noclock_twoway_on_rar(const softsim_gate_t *g, noclock_twoway_t *st,
			  uint16_t rar_ta, float rx_turnaround_ns);
int noclock_twoway_on_ta_cmd(const softsim_gate_t *g, noclock_twoway_t *st,
			     uint8_t ta_cmd, float fine_crs_ns);
int noclock_twoway_update_xtal(noclock_twoway_t *st, int32_t measured_ppb,
			       int32_t threshold_ppb);

#endif /* NOCLOCK_TWOWAY_H_ */
