#include <stdio.h>
#include <string.h>
#include "fastchg/fastchg.h"
#include "fastchg/api.h"

/* Standalone Minimal PD-Sink-Only example (FASTCHG_ENABLE_PD_SINK=1, PD_EMARKER=1,
 * all other protocol stacks disabled). Zero dependency on tests/sim_env.c. */
typedef struct {
    fastchg_ctx_t *fc;
    uint32_t now_ms;
    uint32_t vbus_mv;
    uint32_t ibus_ma;
    uint8_t  peer_msg_id;
} min_sink_hw_t;

static void mock_peer_rx(min_sink_hw_t *h, fastchg_sop_t sop, uint8_t mtype, const uint32_t *objs, uint8_t ndo) {
    uint8_t raw[30];
    uint16_t hdr = pd_hdr_make(mtype, (sop == FASTCHG_SOP) ? 1u : 0u, PD_SPEC_REV_3_X,
                               (sop == FASTCHG_SOP) ? 1u : 0u, h->peer_msg_id++, ndo, false);
    uint8_t i;
    pd_le16_write(raw, hdr);
    for (i = 0; i < ndo; ++i) { pd_le32_write(&raw[2u + (uint16_t)i * 4u], objs[i]); }
    pd_prl_on_phy_rx(&h->fc->pe.prl, sop, raw, (uint16_t)(2u + (uint16_t)ndo * 4u));
}

static fastchg_err_t min_ucpd_init(void *c) { (void)c; return FASTCHG_OK; }
static fastchg_err_t min_ucpd_term(void *c, fastchg_cc_term_t t) { (void)c; (void)t; return FASTCHG_OK; }
static fastchg_err_t min_ucpd_sel(void *c, fastchg_cc_pin_t p) { (void)c; (void)p; return FASTCHG_OK; }
static fastchg_err_t min_ucpd_cc(void *c, uint8_t *c1, uint8_t *c2) { (void)c; *c1 = 2u; *c2 = 0u; return FASTCHG_OK; }
static fastchg_err_t min_ucpd_tx(void *c, fastchg_sop_t sop, const uint8_t *buf, uint16_t len) {
    min_sink_hw_t *h = (min_sink_hw_t *)c;
    uint16_t hdr = (len >= 2u) ? pd_le16_read(buf) : 0u;
    uint8_t mtype = pd_hdr_type(hdr), ndo = pd_hdr_ndo(hdr), mid = pd_hdr_msgid(hdr);
    uint8_t gcrc[2];
    pd_le16_write(gcrc, pd_hdr_make(PD_CTRL_GOODCRC, 1u, PD_SPEC_REV_3_X, 1u, mid, 0u, false));
    pd_prl_on_phy_rx(&h->fc->pe.prl, sop, gcrc, 2u);
    if (sop == FASTCHG_SOP_PRIME && mtype == PD_DATA_VDM) {
        uint32_t vdos[5] = { pd_svdm_hdr(PD_SID_USB_PD, 1u, 0u, PD_VDM_CMDTYPE_ACK, PD_VDM_CMD_DISCOVER_ID),
                             0x18000483u, 0u, 0x00010000u, (2u << 5) | (1u << 9) };
        mock_peer_rx(h, FASTCHG_SOP_PRIME, PD_DATA_VDM, vdos, 5u);
    } else if (sop == FASTCHG_SOP && mtype == PD_DATA_REQUEST && ndo == 1u) {
        mock_peer_rx(h, FASTCHG_SOP, PD_CTRL_ACCEPT, NULL, 0u);
        mock_peer_rx(h, FASTCHG_SOP, PD_CTRL_PS_RDY, NULL, 0u);
    }
    return FASTCHG_OK;
}
static fastchg_err_t min_ucpd_hr(void *c) { (void)c; return FASTCHG_OK; }
static fastchg_err_t min_ucpd_en_rx(void *c, bool en, bool sp) { (void)c; (void)en; (void)sp; return FASTCHG_OK; }
static fastchg_err_t min_ucpd_bist(void *c, bool en) { (void)c; (void)en; return FASTCHG_OK; }
static fastchg_err_t min_set_vbus(void *c, uint32_t mv, uint32_t ma, uint16_t sl) {
    min_sink_hw_t *h = (min_sink_hw_t *)c; (void)sl; h->vbus_mv = mv; h->ibus_ma = ma; return FASTCHG_OK;
}
static fastchg_err_t min_read_tel(void *c, uint32_t *mv, int32_t *ma, int16_t *dc) {
    min_sink_hw_t *h = (min_sink_hw_t *)c;
    if (mv) { *mv = h->vbus_mv; } if (ma) { *ma = (int32_t)h->ibus_ma; } if (dc) { *dc = 250; }
    return FASTCHG_OK;
}
static uint32_t min_now_ms(void *c) { return ((min_sink_hw_t *)c)->now_ms; }
static uint32_t min_now_us(void *c) { return ((min_sink_hw_t *)c)->now_ms * 1000u; }

int main(void) {
    static fastchg_ctx_t fc;
    static min_sink_hw_t hw;
    fastchg_ucpd_hal_t ucpd = { min_ucpd_init, min_ucpd_term, min_ucpd_sel, min_ucpd_cc,
                                min_ucpd_tx, min_ucpd_hr, min_ucpd_hr, min_ucpd_hr, min_ucpd_en_rx, min_ucpd_bist, &hw };
    fastchg_power_ops_t pwr = { min_set_vbus, NULL, NULL, NULL, NULL, min_read_tel, NULL, &hw };
    fastchg_time_ops_t tops = { min_now_ms, min_now_us, &hw };
    fastchg_init_t init;
    fastchg_session_info_t info;
    uint32_t pdos[3], t0;

    memset(&hw, 0, sizeof(hw)); hw.fc = &fc; hw.vbus_mv = 5000u;
    memset(&init, 0, sizeof(init));
    init.ucpd = &ucpd; init.pwr = &pwr; init.time_ops = &tops; init.port_mode = TYPEC_PORT_SNK;
    if (fastchg_init(&fc, &init) != FASTCHG_OK) { return 1; }

    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);
    if (fastchg_api_pd_query_emarker(&fc, FASTCHG_SOP_PRIME) != FASTCHG_OK) { return 1; }

    pdos[0] = pd_pdo_fixed(5000u, 3000u, 0u);
    pdos[1] = pd_pdo_fixed(9000u, 3000u, 0u);
    pdos[2] = pd_pdo_fixed(20000u, 5000u, 0u);
    mock_peer_rx(&hw, FASTCHG_SOP, PD_DATA_SRC_CAP, pdos, 3u);

    if (fastchg_api_pd_request(&fc, 20000u, 5000u) != FASTCHG_OK) { return 1; }
    t0 = hw.now_ms;
    fastchg_poll(&fc, hw.now_ms);
    if (fastchg_api_get_session_info(&fc, &info) != FASTCHG_OK) { return 1; }

    printf("pd_sink_minimal: contract=%u mV / %u mA, cable_max=%u mA, poll_elapsed=%u ms, ctx=%zu B\n",
           (unsigned)info.contract_mv, (unsigned)info.contract_ma,
           (unsigned)info.cable.max_ma, (unsigned)(hw.now_ms - t0), sizeof(fastchg_ctx_t));
    return (info.contract_mv == 20000u && info.contract_ma == 5000u && hw.now_ms == t0) ? 0 : 1;
}
