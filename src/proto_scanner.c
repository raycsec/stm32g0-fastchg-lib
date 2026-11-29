#include <string.h>
#include "fastchg/config.h"
#if FASTCHG_ENABLE_SCANNER
#include "fastchg/fastchg.h"

void fastchg_scanner_init(fastchg_scanner_t *sc, void *pe_ptr, void *dpdm_ptr,
                          const fastchg_interlock_t *il, const void *vendor_arena_ptr) {
    if (!sc) { return; }
    memset(sc, 0, sizeof(*sc));
#if FASTCHG_ENABLE_PD
    sc->pe = (pd_pe_t *)pe_ptr;
#else
    (void)pe_ptr;
#endif
#if FASTCHG_ENABLE_DPDM
    sc->dpdm = (dpdm_engine_t *)dpdm_ptr;
#else
    (void)dpdm_ptr;
#endif
    sc->interlock = il;
    sc->vendor_arena_ptr = vendor_arena_ptr;
}

static uint8_t proto_rank(fastchg_proto_t p) {
    static const uint8_t rank_lut[] = {
        [FASTCHG_PROTO_NONE]          = 0u,
        [FASTCHG_PROTO_TYPEC_DEFAULT] = 10u,
        [FASTCHG_PROTO_TYPEC_1P5A]    = 20u,
        [FASTCHG_PROTO_TYPEC_3P0A]    = 30u,
        [FASTCHG_PROTO_PD_2_0]        = 65u,
        [FASTCHG_PROTO_PD_3_0]        = 70u,
        [FASTCHG_PROTO_PD_3_1_EPR]    = 95u,
        [FASTCHG_PROTO_PD_3_2_AVS]    = 90u,
        [FASTCHG_PROTO_PD_3_3_AVS]    = 100u,
        [FASTCHG_PROTO_PPS]           = 75u,
        [FASTCHG_PROTO_QC4_4PLUS]     = 76u,
        [FASTCHG_PROTO_QC5_5PLUS]     = 80u,
        [FASTCHG_PROTO_SAMSUNG_SFC]   = 77u,
        [FASTCHG_PROTO_SAMSUNG_SFC2]  = 78u,
        [FASTCHG_PROTO_BC12_SDP]      = 5u,
        [FASTCHG_PROTO_BC12_CDP]      = 12u,
        [FASTCHG_PROTO_BC12_DCP]      = 15u,
        [FASTCHG_PROTO_APPLE_2P4A]    = 25u,
        [FASTCHG_PROTO_SAMSUNG_2A]    = 22u,
        [FASTCHG_PROTO_QC2_0]         = 50u,
        [FASTCHG_PROTO_QC3_0]         = 55u,
        [FASTCHG_PROTO_QC3_PLUS]      = 60u,
        [FASTCHG_PROTO_UFCS_1_0]      = 72u,
        [FASTCHG_PROTO_UFCS_2_0]      = 82u,
        [FASTCHG_PROTO_AFC]           = 45u,
        [FASTCHG_PROTO_FCP]           = 44u,
        [FASTCHG_PROTO_MTK_PE_1_1]    = 40u,
        [FASTCHG_PROTO_MTK_PE_2_0]    = 42u,
        [FASTCHG_PROTO_XIAOMI_VDM]    = 88u,
        [FASTCHG_PROTO_OPPO_VOOC]     = 83u,
        [FASTCHG_PROTO_OPPO_SUPERVOOC]= 86u,
        [FASTCHG_PROTO_VIVO_FC]       = 85u,
        [FASTCHG_PROTO_HUAWEI_SCP]    = 84u
    };
    return ((uint32_t)p < (uint32_t)sizeof(rank_lut)) ? rank_lut[(uint32_t)p] : 0u;
}

static void scanner_consider(fastchg_charger_report_t *rep, fastchg_proto_t p, uint32_t mw) {
    rep->proto_mask |= FASTCHG_PROTO_BIT(p);
    if (mw > rep->max_power_mw) { rep->max_power_mw = mw; }
    if (proto_rank(p) > proto_rank((fastchg_proto_t)rep->best_proto)) {
        rep->best_proto = (uint8_t)p;
    }
}

fastchg_err_t fastchg_scanner_run(fastchg_scanner_t *sc, uint32_t now_ms,
                                  fastchg_charger_report_t *out_report) {
#if FASTCHG_ENABLE_PD || FASTCHG_ENABLE_UFCS
    uint8_t i;
#endif
    (void)now_ms;
    if (!sc || !out_report) { return FASTCHG_ERR_INVALID_ARG; }
    memset(out_report, 0, sizeof(*out_report));

#if FASTCHG_ENABLE_PD
    if (sc->pe) {
        out_report->rp_level = (uint8_t)sc->pe->typec.rp_detected;
        if (sc->pe->typec.rp_detected == FASTCHG_RP_3P0A) { scanner_consider(out_report, FASTCHG_PROTO_TYPEC_3P0A, 15000u); }
        else if (sc->pe->typec.rp_detected == FASTCHG_RP_1P5A) { scanner_consider(out_report, FASTCHG_PROTO_TYPEC_1P5A, 7500u); }
        else if (sc->pe->typec.rp_detected == FASTCHG_RP_DEFAULT) { scanner_consider(out_report, FASTCHG_PROTO_TYPEC_DEFAULT, 2500u); }

#if FASTCHG_ENABLE_PD_EMARKER
        out_report->cable = sc->pe->cable;
#endif
        out_report->peer = sc->pe->ext.peer_info;
        out_report->pdo_count = (sc->pe->peer_pdo_count > FASTCHG_MAX_PDOS) ? FASTCHG_MAX_PDOS : sc->pe->peer_pdo_count;
        for (i = 0; i < sc->pe->peer_pdo_count && i < FASTCHG_MAX_PDOS; ++i) {
            const fastchg_pdo_info_t *p = &sc->pe->peer_pdos[i];
            uint32_t mw = (uint32_t)p->pdp_w * 1000u;
            out_report->pdos[i] = *p;
            if (p->raw == 0u) { continue; }
            if (p->kind == FASTCHG_PDO_FIXED) {
                scanner_consider(out_report, (sc->pe->prl.spec_rev >= PD_SPEC_REV_3_X)
                                             ? FASTCHG_PROTO_PD_3_0 : FASTCHG_PROTO_PD_2_0, mw);
                if ((p->flags & FASTCHG_PDO_FLAG_EPR) != 0u || p->max_mv > 20000u) {
                    scanner_consider(out_report, FASTCHG_PROTO_PD_3_1_EPR, mw);
                }
            } else if (p->kind == FASTCHG_PDO_SPR_PPS) {
                scanner_consider(out_report, FASTCHG_PROTO_PPS, mw);
                if (p->max_mv >= 11000u && p->max_ma >= 4500u) { scanner_consider(out_report, FASTCHG_PROTO_SAMSUNG_SFC2, mw); }
                else if (p->max_mv >= 11000u && p->max_ma >= 2750u) { scanner_consider(out_report, FASTCHG_PROTO_SAMSUNG_SFC, mw); }
                if (p->max_mv >= 20000u && p->max_ma >= 5000u) { scanner_consider(out_report, FASTCHG_PROTO_QC5_5PLUS, mw); }
                else if (p->max_mv >= 11000u) { scanner_consider(out_report, FASTCHG_PROTO_QC4_4PLUS, mw); }
            } else if (p->kind == FASTCHG_PDO_SPR_AVS || p->kind == FASTCHG_PDO_EPR_AVS) {
                fastchg_proto_t avs_p = (sc->pe->ext.peer_info.pd_rev_minor >= 3u)
                                            ? FASTCHG_PROTO_PD_3_3_AVS : FASTCHG_PROTO_PD_3_2_AVS;
                scanner_consider(out_report, avs_p, mw);
            } else if (p->kind == FASTCHG_PDO_BATTERY || p->kind == FASTCHG_PDO_VARIABLE) {
                scanner_consider(out_report, (sc->pe->prl.spec_rev >= PD_SPEC_REV_3_X)
                                             ? FASTCHG_PROTO_PD_3_0 : FASTCHG_PROTO_PD_2_0, mw);
            }
        }
    }
#endif

#if FASTCHG_ENABLE_DPDM
    if (sc->dpdm && sc->dpdm->active_proto != FASTCHG_PROTO_NONE) {
        uint32_t mw = ((uint32_t)sc->dpdm->current_mv * (uint32_t)sc->dpdm->current_ma) / 1000u;
        scanner_consider(out_report, (fastchg_proto_t)sc->dpdm->active_proto, mw);
#if FASTCHG_ENABLE_UFCS
        if (sc->dpdm->state == DPDM_STATE_UFCS_ACTIVE) {
            out_report->ufcs_cap_count = (sc->dpdm->ov.ufcs.cap_count > FASTCHG_MAX_UFCS_CAPS) ? FASTCHG_MAX_UFCS_CAPS : sc->dpdm->ov.ufcs.cap_count;
            for (i = 0; i < sc->dpdm->ov.ufcs.cap_count && i < FASTCHG_MAX_UFCS_CAPS; ++i) {
                uint32_t cap_mw = ((uint32_t)sc->dpdm->ov.ufcs.caps[i].max_mv *
                                   (uint32_t)sc->dpdm->ov.ufcs.caps[i].max_ma) / 1000u;
                out_report->ufcs_caps[i] = sc->dpdm->ov.ufcs.caps[i];
                if (cap_mw > out_report->max_power_mw) { out_report->max_power_mw = cap_mw; }
            }
        }
#endif
    }
#endif

#if FASTCHG_ENABLE_XIAOMI || FASTCHG_ENABLE_VOOC || FASTCHG_ENABLE_VIVO || FASTCHG_ENABLE_SCP
    if (sc->interlock && sc->vendor_arena_ptr) {
        const fastchg_vendor_arena_t *va = (const fastchg_vendor_arena_t *)sc->vendor_arena_ptr;
#if FASTCHG_ENABLE_XIAOMI
        if (sc->interlock->arena_owner == FASTCHG_ARENA_XIAOMI && va->xiaomi.authenticated) {
            scanner_consider(out_report, FASTCHG_PROTO_XIAOMI_VDM,
                             ((uint32_t)va->xiaomi.max_mv * va->xiaomi.max_ma) / 1000u);
            out_report->vendor_max_mv = va->xiaomi.max_mv;
            out_report->vendor_max_ma = va->xiaomi.max_ma;
        }
#endif
#if FASTCHG_ENABLE_VOOC
        if (sc->interlock->arena_owner == FASTCHG_ARENA_VOOC && va->vooc.authenticated) {
            scanner_consider(out_report, va->vooc.is_supervooc ? FASTCHG_PROTO_OPPO_SUPERVOOC : FASTCHG_PROTO_OPPO_VOOC,
                             ((uint32_t)va->vooc.max_mv * va->vooc.max_ma) / 1000u);
            out_report->vendor_max_mv = va->vooc.max_mv;
            out_report->vendor_max_ma = va->vooc.max_ma;
        }
#endif
#if FASTCHG_ENABLE_VIVO
        if (sc->interlock->arena_owner == FASTCHG_ARENA_VIVO && va->vivo.authenticated) {
            scanner_consider(out_report, FASTCHG_PROTO_VIVO_FC,
                             ((uint32_t)va->vivo.max_mv * va->vivo.max_ma) / 1000u);
            out_report->vendor_max_mv = va->vivo.max_mv;
            out_report->vendor_max_ma = va->vivo.max_ma;
        }
#endif
#if FASTCHG_ENABLE_SCP
        if (sc->interlock->arena_owner == FASTCHG_ARENA_SCP && va->scp.authenticated) {
            scanner_consider(out_report, FASTCHG_PROTO_HUAWEI_SCP,
                             ((uint32_t)va->scp.max_mv * va->scp.max_ma) / 1000u);
            out_report->vendor_max_mv = va->scp.max_mv;
            out_report->vendor_max_ma = va->scp.max_ma;
        }
#endif
    }
#endif

    sc->scan_complete = true;
    return FASTCHG_OK;
}

fastchg_err_t fastchg_scanner_lock_protocol(fastchg_scanner_t *sc, fastchg_proto_t proto,
                                            uint32_t target_mv, uint32_t target_ma) {
    if (!sc) { return FASTCHG_ERR_INVALID_ARG; }
    switch (proto) {
#if FASTCHG_ENABLE_PD
        case FASTCHG_PROTO_PD_2_0:
        case FASTCHG_PROTO_PD_3_0:
        case FASTCHG_PROTO_PD_3_1_EPR:
        case FASTCHG_PROTO_PD_3_2_AVS:
        case FASTCHG_PROTO_PD_3_3_AVS:
        case FASTCHG_PROTO_PPS:
        case FASTCHG_PROTO_QC4_4PLUS:
        case FASTCHG_PROTO_QC5_5PLUS:
        case FASTCHG_PROTO_SAMSUNG_SFC:
        case FASTCHG_PROTO_SAMSUNG_SFC2:
            return sc->pe ? pd_pe_request_power(sc->pe, target_mv, target_ma) : FASTCHG_ERR_NOT_READY;
#endif
#if FASTCHG_ENABLE_QC
        case FASTCHG_PROTO_QC2_0:
            return sc->dpdm ? dpdm_sink_qc2_set_mv(sc->dpdm, target_mv) : FASTCHG_ERR_NOT_READY;
        case FASTCHG_PROTO_QC3_0:
            return sc->dpdm ? dpdm_sink_qc3_set_mv(sc->dpdm, target_mv, false) : FASTCHG_ERR_NOT_READY;
        case FASTCHG_PROTO_QC3_PLUS:
            return sc->dpdm ? dpdm_sink_qc3_set_mv(sc->dpdm, target_mv, true) : FASTCHG_ERR_NOT_READY;
#endif
#if FASTCHG_ENABLE_UFCS
        case FASTCHG_PROTO_UFCS_1_0:
        case FASTCHG_PROTO_UFCS_2_0:
            return sc->dpdm ? dpdm_sink_ufcs_request(sc->dpdm, target_mv, target_ma) : FASTCHG_ERR_NOT_READY;
#endif
#if FASTCHG_ENABLE_AFC_FCP
        case FASTCHG_PROTO_AFC:
            return sc->dpdm ? dpdm_sink_afc_request(sc->dpdm, target_mv) : FASTCHG_ERR_NOT_READY;
        case FASTCHG_PROTO_FCP:
            return sc->dpdm ? dpdm_sink_fcp_request(sc->dpdm, target_mv) : FASTCHG_ERR_NOT_READY;
#endif
#if FASTCHG_ENABLE_MTK_PE
        case FASTCHG_PROTO_MTK_PE_1_1:
            return sc->dpdm ? dpdm_sink_mtk_pe_request(sc->dpdm, target_mv, false) : FASTCHG_ERR_NOT_READY;
        case FASTCHG_PROTO_MTK_PE_2_0:
            return sc->dpdm ? dpdm_sink_mtk_pe_request(sc->dpdm, target_mv, true) : FASTCHG_ERR_NOT_READY;
#endif
#if FASTCHG_ENABLE_XIAOMI
        case FASTCHG_PROTO_XIAOMI_VDM:
            (void)target_mv; (void)target_ma; return FASTCHG_OK;
#endif
#if FASTCHG_ENABLE_VOOC
        case FASTCHG_PROTO_OPPO_VOOC:
#if FASTCHG_ENABLE_VOOC_SUPERVOOC
        case FASTCHG_PROTO_OPPO_SUPERVOOC:
#endif
            (void)target_mv; (void)target_ma; return FASTCHG_OK;
#endif
#if FASTCHG_ENABLE_VIVO
        case FASTCHG_PROTO_VIVO_FC:
            (void)target_mv; (void)target_ma; return FASTCHG_OK;
#endif
#if FASTCHG_ENABLE_SCP
        case FASTCHG_PROTO_HUAWEI_SCP:
            (void)target_mv; (void)target_ma; return FASTCHG_OK;
#endif
        default:
            (void)target_mv; (void)target_ma;
            return FASTCHG_ERR_NO_SUPPORT;
    }
}

#else
typedef int fastchg_scanner_disabled_t;
#endif
