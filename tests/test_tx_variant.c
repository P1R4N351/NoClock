/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host verification for SoftSIM-gated RX/TX variant (synthetic dummy TLV only). */
#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "softsim_gate.h"
#include "noclock_twoway.h"

static const char DUMMY_TLV[] =
    "0112080910101000000010"
    "021498000000000000000001"
    "032011111111111111111111111111111111"
    "042022222222222222222222222222222222"
    "050400000000";

static int g_fails;
static void chk(bool ok, const char *msg)
{
    printf("  %-56s %s\n", msg, ok ? "ok" : "FAIL");
    if (!ok) g_fails++;
}
static bool nearf(float a, float b, float tol) { return fabsf(a - b) <= tol; }

int main(void)
{

    softsim_gate_t g = {0};
    noclock_twoway_t st = {0};
    noclock_twtt_probe_t probes[6] = {
        {-120, 22, 1}, {-60, 22, 1}, {-20, 23, 1},
        {20, 23, 1}, {60, 24, 1}, {120, 24, 1},
    };
    noclock_twtt_fit_t fit = {0};
    chk(noclock_twoway_on_rar(&g, &st, 24, 0.0f) == -EACCES, "unarmed gate rejects RAR calibration");
    chk(noclock_twoway_vernier_fit(&g, probes, 6U, &fit) == -EACCES, "unarmed gate rejects vernier fit");
    chk(softsim_gate_load_hex(&g, "bad", 3) == -EINVAL, "malformed TLV rejected");
    chk(softsim_gate_load_hex(&g, DUMMY_TLV, sizeof(DUMMY_TLV) - 1U) == 0, "valid dummy 130-hex TLV arms gate");
    chk(noclock_twoway_on_rar(&g, &st, 24, 0.0f) == 0, "TA=24 accepted");
    chk(nearf(st.oneway_range_m, 1873.70f, 0.2f), "TA=24 -> 1873.7 m one-way");
    chk(noclock_twoway_on_ta_cmd(&g, &st, 30, 10.0f) == 0 && st.current_ta == 23, "TA cmd 30 -> TA=23");
    chk(noclock_twoway_update_xtal(&st, -3646, 500) == 1 && st.persist_recommended, "0 -> -3646 ppb triggers persist");
    chk(noclock_twoway_vernier_fit(&g, probes, 6U, &fit) == 0 && fit.ok && fit.mu_ta > 22.0 && fit.mu_ta < 24.0, "armed vernier fit ok");
    softsim_gate_clear(&g);
    chk(noclock_twoway_on_rar(&g, &st, 23, 0.0f) == -EACCES, "clear disarms gate");
    chk(noclock_twoway_vernier_fit(&g, probes, 6U, &fit) == -EACCES, "cleared gate rejects vernier fit");
    printf("NoClock_TX_VARIANT_TEST fails=%d\n", g_fails);
    return g_fails ? 1 : 0;
}
