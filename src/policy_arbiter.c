#include <string.h>
#include "fastchg/config.h"
#if FASTCHG_ENABLE_POLICY
#include "fastchg/policy_arbiter.h"

void fastchg_policy_default_cfg(fastchg_policy_cfg_t *cfg) {
    if (!cfg) { return; }
    cfg->headroom_mv = 1200u;
    cfg->dual_slot_min_mv = 20000u;
    cfg->dual_slot_max_mv = 28000u;
    cfg->temp_derate_deci_c = 550;
    cfg->max_system_ma = 5000u;
}

fastchg_err_t fastchg_policy_compute(const fastchg_policy_cfg_t *cfg,
                                     const fastchg_bms_ops_t *bms,
                                     const fastchg_charger_report_t *report,
                                     int16_t board_temp_deci_c,
                                     fastchg_policy_decision_t *out) {
    uint8_t bat_cnt = 0u, active_slots = 0u, i;
    uint32_t max_vbat_mv = 0u, target_mv = 5000u, target_ma = 3000u;

    if (!cfg || !report || !out) { return FASTCHG_ERR_INVALID_ARG; }
    memset(out, 0, sizeof(*out));
    out->chosen_proto = report->best_proto;

    if (bms && bms->get_battery_count && bms->get_battery_info) {
        bat_cnt = bms->get_battery_count(bms->ctx);
        for (i = 0; i < bat_cnt && i < FASTCHG_MAX_BATTERIES; ++i) {
            fastchg_battery_info_t bi;
            if (bms->get_battery_info(bms->ctx, i, &bi) == FASTCHG_OK &&
                (bi.flags & (FASTCHG_BAT_PRESENT | FASTCHG_BAT_CHARGING)) ==
                (FASTCHG_BAT_PRESENT | FASTCHG_BAT_CHARGING)) {
                active_slots++;
                if (bi.voltage_mv > max_vbat_mv) { max_vbat_mv = bi.voltage_mv; }
            }
        }
    }

    if (active_slots >= 2u) {
        out->flags |= POLICY_DEC_DUAL_SLOT;
        target_mv = ((report->cable.flags & (FASTCHG_CBL_VERIFIED | FASTCHG_CBL_EPR)) ==
                     (FASTCHG_CBL_VERIFIED | FASTCHG_CBL_EPR) &&
                     (report->proto_mask & FASTCHG_PROTO_BIT(FASTCHG_PROTO_PD_3_1_EPR)))
                        ? cfg->dual_slot_max_mv : cfg->dual_slot_min_mv;
        target_ma = cfg->max_system_ma;
    } else if (active_slots == 1u && max_vbat_mv > 0u) {
        target_mv = max_vbat_mv + cfg->headroom_mv;
        if (target_mv < 5000u) { target_mv = 5000u; }
        target_ma = cfg->max_system_ma;
    } else {
        target_mv = 5000u;
        target_ma = 1500u;
    }

    /* Apply USB-PD E-Marker 3A/20V clamp only for USB-PD protocols */
    if (out->chosen_proto >= FASTCHG_PROTO_PD_2_0 && out->chosen_proto <= FASTCHG_PROTO_SAMSUNG_SFC2) {
        if ((report->cable.flags & FASTCHG_CBL_VERIFIED) == 0u) {
            if (target_ma > 3000u) { target_ma = 3000u; out->flags |= POLICY_DEC_CABLE_CLAMPED; }
            if (target_mv > 20000u) { target_mv = 20000u; out->flags |= POLICY_DEC_CABLE_CLAMPED; }
        } else {
            if (report->cable.max_ma > 0u && target_ma > report->cable.max_ma) { target_ma = report->cable.max_ma; out->flags |= POLICY_DEC_CABLE_CLAMPED; }
            if (report->cable.max_mv > 0u && target_mv > report->cable.max_mv) { target_mv = report->cable.max_mv; out->flags |= POLICY_DEC_CABLE_CLAMPED; }
        }
    }
    /* Quantize continuous target voltage for discrete-step legacy protocols */
    if (out->chosen_proto == FASTCHG_PROTO_QC2_0) {
        target_mv = (target_mv >= 20000u) ? 20000u : (target_mv >= 12000u) ? 12000u : (target_mv >= 9000u) ? 9000u : 5000u;
    } else if (out->chosen_proto == FASTCHG_PROTO_AFC) {
        target_mv = 9000u;
    } else if (out->chosen_proto == FASTCHG_PROTO_FCP) {
        target_mv = (target_mv >= 12000u) ? 12000u : (target_mv >= 9000u) ? 9000u : 5000u;
    }

    if (board_temp_deci_c >= cfg->temp_derate_deci_c) {
        uint32_t floor_ma = (target_ma < 500u) ? target_ma : 500u;
        target_ma = (target_ma * 50u) / 100u;
        if (target_ma < floor_ma) { target_ma = floor_ma; }
        out->flags |= POLICY_DEC_THERMAL_DERATED;
    }

    out->desired_vbus_mv = (target_mv > 65535u) ? 65535u : (uint16_t)target_mv;
    out->desired_ibus_ma = (target_ma > 65535u) ? 65535u : (uint16_t)target_ma;
    return FASTCHG_OK;
}

fastchg_err_t fastchg_policy_apply(const fastchg_policy_decision_t *dec,
                                   void *pe_ptr, void *dpdm_ptr) {
    (void)pe_ptr;
    (void)dpdm_ptr;
    if (!dec) { return FASTCHG_ERR_INVALID_ARG; }
    switch ((fastchg_proto_t)dec->chosen_proto) {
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
            return pe_ptr ? pd_pe_request_power((pd_pe_t *)pe_ptr, dec->desired_vbus_mv, dec->desired_ibus_ma)
                          : FASTCHG_ERR_NOT_READY;
#endif
#if FASTCHG_ENABLE_UFCS
        case FASTCHG_PROTO_UFCS_1_0:
        case FASTCHG_PROTO_UFCS_2_0:
            return dpdm_ptr ? dpdm_sink_ufcs_request((dpdm_engine_t *)dpdm_ptr, dec->desired_vbus_mv, dec->desired_ibus_ma)
                            : FASTCHG_ERR_NOT_READY;
#endif
#if FASTCHG_ENABLE_QC
        case FASTCHG_PROTO_QC3_PLUS:
            return dpdm_ptr ? dpdm_sink_qc3_set_mv((dpdm_engine_t *)dpdm_ptr, dec->desired_vbus_mv, true) : FASTCHG_ERR_NOT_READY;
        case FASTCHG_PROTO_QC3_0:
            return dpdm_ptr ? dpdm_sink_qc3_set_mv((dpdm_engine_t *)dpdm_ptr, dec->desired_vbus_mv, false) : FASTCHG_ERR_NOT_READY;
        case FASTCHG_PROTO_QC2_0:
            return dpdm_ptr ? dpdm_sink_qc2_set_mv((dpdm_engine_t *)dpdm_ptr, dec->desired_vbus_mv) : FASTCHG_ERR_NOT_READY;
#endif
#if FASTCHG_ENABLE_AFC_FCP
        case FASTCHG_PROTO_AFC:
            return dpdm_ptr ? dpdm_sink_afc_request((dpdm_engine_t *)dpdm_ptr, dec->desired_vbus_mv) : FASTCHG_ERR_NOT_READY;
        case FASTCHG_PROTO_FCP:
            return dpdm_ptr ? dpdm_sink_fcp_request((dpdm_engine_t *)dpdm_ptr, dec->desired_vbus_mv) : FASTCHG_ERR_NOT_READY;
#endif
#if FASTCHG_ENABLE_MTK_PE
        case FASTCHG_PROTO_MTK_PE_1_1:
            return dpdm_ptr ? dpdm_sink_mtk_pe_request((dpdm_engine_t *)dpdm_ptr, dec->desired_vbus_mv, false) : FASTCHG_ERR_NOT_READY;
        case FASTCHG_PROTO_MTK_PE_2_0:
            return dpdm_ptr ? dpdm_sink_mtk_pe_request((dpdm_engine_t *)dpdm_ptr, dec->desired_vbus_mv, true) : FASTCHG_ERR_NOT_READY;
#endif
        case FASTCHG_PROTO_TYPEC_DEFAULT:
        case FASTCHG_PROTO_TYPEC_1P5A:
        case FASTCHG_PROTO_TYPEC_3P0A:
        case FASTCHG_PROTO_BC12_SDP:
        case FASTCHG_PROTO_BC12_CDP:
        case FASTCHG_PROTO_BC12_DCP:
        case FASTCHG_PROTO_APPLE_2P4A:
        case FASTCHG_PROTO_SAMSUNG_2A:
#if FASTCHG_ENABLE_XIAOMI
        case FASTCHG_PROTO_XIAOMI_VDM:
#endif
#if FASTCHG_ENABLE_VOOC
        case FASTCHG_PROTO_OPPO_VOOC:
#if FASTCHG_ENABLE_VOOC_SUPERVOOC
        case FASTCHG_PROTO_OPPO_SUPERVOOC:
#endif
#endif
#if FASTCHG_ENABLE_VIVO
        case FASTCHG_PROTO_VIVO_FC:
#endif
#if FASTCHG_ENABLE_SCP
        case FASTCHG_PROTO_HUAWEI_SCP:
#endif
            return FASTCHG_OK;
        default:
            return FASTCHG_ERR_NO_SUPPORT;
    }
}

#else
typedef int fastchg_policy_disabled_t;
#endif
