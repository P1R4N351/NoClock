/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* NoClock v1.1.0: two-way TA propagation removal & crystal persistence (0 B .data/.bss). */
#include "noclock_twoway.h"

#include <errno.h>
#include <stdlib.h>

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
