#include <stdio.h>
#include <string.h>
#include "fastchg/fastchg.h"
#include "sim_env.h"

static uint32_t xorshift32(uint32_t *state) {
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

/* Deterministic fuzz harness for USB-PD PRL RX and UFCS frame decoder (4096 iterations each) */
int main(void) {
    static sim_env_t env;
    static fastchg_ctx_t fc;
    uint32_t rng = 0x20261129u;
    uint32_t i, pd_cases = 0u, ufcs_cases = 0u;
    uint8_t buf[64];
    memset(buf, 0, sizeof(buf));

    sim_env_init(&env, &fc, TYPEC_PORT_DRP);
    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);

    for (i = 0u; i < 4096u; ++i) {
        uint16_t len = (uint16_t)(xorshift32(&rng) % (uint32_t)sizeof(buf));
        uint16_t k;
        fastchg_sop_t sop = (fastchg_sop_t)(xorshift32(&rng) % 3u);
        for (k = 0u; k < len; ++k) { buf[k] = (uint8_t)(xorshift32(&rng) & 0xFFu); }
        pd_prl_on_phy_rx(&fc.pe.prl, sop, buf, len);
        pd_cases++;
    }

    for (i = 0u; i < 4096u; ++i) {
        uint16_t len = (uint16_t)(xorshift32(&rng) % (uint32_t)sizeof(buf));
        uint16_t k;
        uint8_t addr = 0u, mnum = 0u, ver = 0u, mtype = 0u, cmd = 0u, plen = 0u;
        const uint8_t *pl = NULL;
        for (k = 0u; k < len; ++k) { buf[k] = (uint8_t)(xorshift32(&rng) & 0xFFu); }
        if ((i & 3u) == 0u && len >= 6u) { buf[0] = UFCS_SYNC_BYTE; }
        (void)dpdm_ufcs_decode_frame(buf, len, &addr, &mnum, &ver, &mtype, &cmd, &pl, &plen);
        ufcs_cases++;
    }

    printf("fuzz_pd_ufcs: %u PD RX + %u UFCS decode fuzz frames passed (0 crashes)\n",
           (unsigned)pd_cases, (unsigned)ufcs_cases);
    return 0;
}
