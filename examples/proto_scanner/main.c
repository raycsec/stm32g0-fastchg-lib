#include <stdio.h>
#include <string.h>
#include "fastchg/fastchg.h"
#include "fastchg/api.h"

/* Standalone non-destructive charger & E-Marker cable auto-detector example.
 * Zero dependency on tests/sim_env.c. */
typedef struct {
    fastchg_ctx_t *fc;
    uint32_t now_ms;
    uint32_t vbus_mv;
    uint8_t  peer_msg_id;
} scan_hw_t;

static void scan_peer_rx(scan_hw_t *h, fastchg_sop_t sop, uint8_t mtype, const uint32_t *objs, uint8_t ndo) {
    uint8_t raw[30];
    uint16_t hdr = pd_hdr_make(mtype, (sop == FASTCHG_SOP) ? 1u : 0u, PD_SPEC_REV_3_X,
                               (sop == FASTCHG_SOP) ? 1u : 0u, h->peer_msg_id++, ndo, false);
    uint8_t i;
    pd_le16_write(raw, hdr);
    for (i = 0; i < ndo; ++i) { pd_le32_write(&raw[2u + (uint16_t)i * 4u], objs[i]); }
    pd_prl_on_phy_rx(&h->fc->pe.prl, sop, raw, (uint16_t)(2u + (uint16_t)ndo * 4u));
}

static fastchg_err_t sc_ucpd_init(void *c) { (void)c; return FASTCHG_OK; }
static fastchg_err_t sc_ucpd_term(void *c, fastchg_cc_term_t t) { (void)c; (void)t; return FASTCHG_OK; }
static fastchg_err_t sc_ucpd_sel(void *c, fastchg_cc_pin_t p) { (void)c; (void)p; return FASTCHG_OK; }
static fastchg_err_t sc_ucpd_cc(void *c, uint8_t *c1, uint8_t *c2) { (void)c; *c1 = 2u; *c2 = 0u; return FASTCHG_OK; }
static fastchg_err_t sc_ucpd_tx(void *c, fastchg_sop_t sop, const uint8_t *buf, uint16_t len) {
    scan_hw_t *h = (scan_hw_t *)c;
    uint16_t hdr = (len >= 2u) ? pd_le16_read(buf) : 0u;
    uint8_t mtype = pd_hdr_type(hdr), ndo = pd_hdr_ndo(hdr), mid = pd_hdr_msgid(hdr);
    uint8_t gcrc[2];
    pd_le16_write(gcrc, pd_hdr_make(PD_CTRL_GOODCRC, 1u, PD_SPEC_REV_3_X, 1u, mid, 0u, false));
    pd_prl_on_phy_rx(&h->fc->pe.prl, sop, gcrc, 2u);
    if (sop == FASTCHG_SOP_PRIME && mtype == PD_DATA_VDM) {
        uint32_t vdos[5] = { pd_svdm_hdr(PD_SID_USB_PD, 1u, 0u, PD_VDM_CMDTYPE_ACK, PD_VDM_CMD_DISCOVER_ID),
                             0x18000483u, 0u, 0x00010000u, (2u << 5) | (1u << 9) };
        scan_peer_rx(h, FASTCHG_SOP_PRIME, PD_DATA_VDM, vdos, 5u);
    } else if (sop == FASTCHG_SOP && mtype == PD_DATA_REQUEST && ndo == 1u) {
        scan_peer_rx(h, FASTCHG_SOP, PD_CTRL_ACCEPT, NULL, 0u);
        scan_peer_rx(h, FASTCHG_SOP, PD_CTRL_PS_RDY, NULL, 0u);
    }
    return FASTCHG_OK;
}
static fastchg_err_t sc_ucpd_hr(void *c) { (void)c; return FASTCHG_OK; }
static fastchg_err_t sc_ucpd_en_rx(void *c, bool en, bool sp) { (void)c; (void)en; (void)sp; return FASTCHG_OK; }
static fastchg_err_t sc_ucpd_bist(void *c, bool en) { (void)c; (void)en; return FASTCHG_OK; }
static fastchg_err_t sc_read_tel(void *c, uint32_t *mv, int32_t *ma, int16_t *dc) {
    scan_hw_t *h = (scan_hw_t *)c;
    if (mv) { *mv = h->vbus_mv; } if (ma) { *ma = 0; } if (dc) { *dc = 250; }
    return FASTCHG_OK;
}
static uint32_t sc_now_ms(void *c) { return ((scan_hw_t *)c)->now_ms; }
static uint32_t sc_now_us(void *c) { return ((scan_hw_t *)c)->now_ms * 1000u; }

int main(void) {
    static fastchg_ctx_t fc;
    static scan_hw_t hw;
    fastchg_ucpd_hal_t ucpd = { sc_ucpd_init, sc_ucpd_term, sc_ucpd_sel, sc_ucpd_cc,
                                sc_ucpd_tx, sc_ucpd_hr, sc_ucpd_hr, sc_ucpd_hr, sc_ucpd_en_rx, sc_ucpd_bist, &hw };
    fastchg_power_ops_t pwr = { NULL, NULL, NULL, NULL, NULL, sc_read_tel, NULL, &hw };
    fastchg_time_ops_t tops = { sc_now_ms, sc_now_us, &hw };
    fastchg_init_t init;
    fastchg_charger_report_t report;
    uint32_t pdos[5];

    memset(&hw, 0, sizeof(hw)); hw.fc = &fc; hw.vbus_mv = 5000u;
    memset(&init, 0, sizeof(init));
    init.ucpd = &ucpd; init.pwr = &pwr; init.time_ops = &tops; init.port_mode = TYPEC_PORT_DRP;
    if (fastchg_init(&fc, &init) != FASTCHG_OK) { return 1; }

    pd_pe_on_attach(&fc.pe, FASTCHG_ROLE_SINK, FASTCHG_CC1);

    /* Interrogate SOP' E-Marker cable */
    if (fastchg_api_pd_query_emarker(&fc, FASTCHG_SOP_PRIME) != FASTCHG_OK) { return 1; }

    /* Receive multi-rail Source_Capabilities (Fixed + PPS + SPR AVS) */
    pdos[0] = pd_pdo_fixed(5000u, 3000u, 0u);
    pdos[1] = pd_pdo_fixed(9000u, 3000u, 0u);
    pdos[2] = pd_pdo_fixed(20000u, 5000u, 0u);
    pdos[3] = pd_pdo_spr_pps(3300u, 21000u, 5000u, false);
    pdos[4] = pd_pdo_spr_avs(3000u, 5000u);
    scan_peer_rx(&hw, FASTCHG_SOP, PD_DATA_SRC_CAP, pdos, 5u);

    fastchg_poll(&fc, hw.now_ms);
    memset(&report, 0, sizeof(report));
    if (fastchg_scan_charger(&fc, &report) != FASTCHG_OK) { return 1; }

    printf("proto_scanner: best_proto=%u, max_power=%u mW, pdos=%u, cable_max=%u mA / %u mV\n",
           (unsigned)report.best_proto, (unsigned)report.max_power_mw,
           (unsigned)report.pdo_count, (unsigned)report.cable.max_ma, (unsigned)report.cable.max_mv);
    return (report.pdo_count == 5u && report.max_power_mw >= 100000u) ? 0 : 1;
}
