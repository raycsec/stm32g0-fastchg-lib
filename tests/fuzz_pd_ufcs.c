/*
 * Deterministic malformed-frame fuzz harness.
 *
 * Runs a fixed pseudo-random corpus so failures are reproducible, and is
 * intended to be executed under ASan/UBSan.  It exercises the PD receive
 * path, the extended-message dispatcher, and UFCS decode/source handling.
 */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include "fastchg/fastchg.h"
#include "fastchg/pd_prl.h"
#include "fastchg/pd_ext_msgs.h"
#include "fastchg/dpdm.h"

static uint32_t s_rng = 0x12345678u;
static uint8_t rnd8(void) {
    s_rng ^= s_rng << 13; s_rng ^= s_rng >> 17; s_rng ^= s_rng << 5;
    return (uint8_t)(s_rng >> 24);
}
static uint32_t rnd32(void) {
    s_rng ^= s_rng << 13; s_rng ^= s_rng >> 17; s_rng ^= s_rng << 5;
    return s_rng;
}

#if FASTCHG_ENABLE_PD
static fastchg_err_t stub_tx_packet(void *ctx, fastchg_sop_t sop, const uint8_t *buf, uint16_t len) {
    (void)ctx; (void)sop; (void)buf; (void)len;
    return FASTCHG_OK;
}

static void fuzz_prl(unsigned iters) {
    fastchg_ucpd_hal_t hal;
    pd_prl_t prl;
    uint8_t frame[80];
    unsigned n;

    memset(&hal, 0, sizeof(hal));
    hal.tx_packet = stub_tx_packet;
    pd_prl_init(&prl, &hal, NULL, NULL, NULL, NULL);

    for (n = 0u; n < iters; ++n) {
        uint16_t len = (uint16_t)(1u + (rnd32() % 79u));
        uint16_t i;
        fastchg_sop_t sop = (fastchg_sop_t)(rnd32() % 3u);
        for (i = 0u; i < len; ++i) { frame[i] = rnd8(); }
        pd_prl_on_phy_rx(&prl, sop, frame, len);
        if ((n % 7u) == 0u) { pd_prl_tick(&prl, (uint32_t)n); }
        if ((n % 31u) == 0u) { pd_prl_on_phy_hard_reset(&prl); }
    }
}

static void fuzz_ext(unsigned iters) {
    pd_ext_engine_t eng;
    fastchg_ucpd_hal_t hal;
    pd_prl_t prl;
    pd_prl_msg_t msg;
    fastchg_pdo_info_t pdos[FASTCHG_MAX_PDOS];
    uint8_t cnt;
    unsigned n;

    memset(&hal, 0, sizeof(hal));
    hal.tx_packet = stub_tx_packet;
    pd_ext_init(&eng, NULL, NULL, NULL);
    pd_prl_init(&prl, &hal, NULL, NULL, NULL, NULL);

    for (n = 0u; n < iters; ++n) {
        uint16_t i;
        memset(&msg, 0, sizeof(msg));
        msg.sop = FASTCHG_SOP;
        msg.is_extended = ((rnd32() & 1u) != 0u);
        msg.header = pd_hdr_make((uint8_t)(rnd32() & 0x1Fu), (uint8_t)(rnd32() & 1u),
                                 PD_SPEC_REV_3_X, (uint8_t)(rnd32() & 1u),
                                 (uint8_t)(rnd32() & 7u), (uint8_t)(rnd32() & 7u),
                                 (uint8_t)(rnd32() & 1u));
        msg.data_len = (uint16_t)(rnd32() % (FASTCHG_EXT_BUF_SIZE + 1u));
        if (msg.data_len > FASTCHG_EXT_BUF_SIZE) { msg.data_len = FASTCHG_EXT_BUF_SIZE; }
        for (i = 0u; i < msg.data_len; ++i) { msg.data[i] = rnd8(); }
        cnt = (uint8_t)(n % (FASTCHG_MAX_PDOS + 1u));
        (void)pd_ext_handle_rx(&eng, &prl, &msg, pdos, &cnt);
    }
}
#endif

#if FASTCHG_ENABLE_DPDM && FASTCHG_ENABLE_UFCS
static fastchg_err_t stub_uart_tx(void *ctx, const uint8_t *buf, uint16_t len) {
    (void)ctx; (void)buf; (void)len;
    return FASTCHG_OK;
}

static void fuzz_ufcs(unsigned iters) {
    fastchg_dpdm_hal_t hw;
    dpdm_engine_t eng;
    uint8_t frame[80];
    unsigned n;

    memset(&hw, 0, sizeof(hw));
    hw.uart_tx = stub_uart_tx;
    dpdm_init(&eng, &hw, NULL, NULL, NULL, NULL, NULL, NULL);

    for (n = 0u; n < iters; ++n) {
        uint16_t len = (uint16_t)(rnd32() % 79u);
        uint16_t i;
        uint8_t addr, mnum, ver, mtype, cmd, plen;
        const uint8_t *pl;
        for (i = 0u; i < len; ++i) { frame[i] = rnd8(); }
        if ((n & 1u) != 0u && len > 0u) { frame[0] = UFCS_SYNC_BYTE; }
        (void)dpdm_ufcs_decode_frame(frame, len, &addr, &mnum, &ver, &mtype, &cmd, &pl, &plen);
        (void)dpdm_source_handle_ufcs_rx(&eng, frame, len);
    }
}
#endif

int main(void) {
#if FASTCHG_ENABLE_PD
    fuzz_prl(4000u);
    fuzz_ext(4000u);
#endif
#if FASTCHG_ENABLE_DPDM && FASTCHG_ENABLE_UFCS
    fuzz_ufcs(4000u);
#endif
    printf("fuzz_pd_ufcs: completed without sanitizer failure\n");
    return 0;
}
