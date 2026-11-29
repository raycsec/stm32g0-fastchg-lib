#include <string.h>
#include "fastchg/api.h"

#if FASTCHG_ENABLE_PD || FASTCHG_ENABLE_WIRE_OBSERVER || FASTCHG_ENABLE_PLUGIN_API || FASTCHG_ENABLE_XIAOMI || FASTCHG_ENABLE_VOOC || FASTCHG_ENABLE_VIVO || FASTCHG_ENABLE_SCP
static uint32_t api_now_ms(const fastchg_ctx_t *ctx) {
    return (ctx && ctx->time_ops && ctx->time_ops->now_ms)
               ? ctx->time_ops->now_ms(ctx->time_ops->ctx) : 0u;
}
#endif

#if FASTCHG_ENABLE_WIRE_OBSERVER
static void api_emit_wire(fastchg_ctx_t *ctx, uint8_t dir, uint8_t bus, uint8_t proto,
                          uint8_t sop, uint8_t mtype, bool is_ext, uint16_t hdr,
                          const uint8_t *raw, uint16_t len) {
    if (!ctx) { return; }
    if (dir == FASTCHG_DIR_TX) {
        ctx->last_tx_header = hdr; ctx->last_tx_len = len;
        ctx->last_tx_sop = sop; ctx->last_tx_msg_type = mtype; ctx->last_tx_bus = bus;
        if (bus != FASTCHG_BUS_CC) { ctx->dpdm_tx_cnt++; }
    } else {
        ctx->last_rx_header = hdr; ctx->last_rx_len = len;
        ctx->last_rx_sop = sop; ctx->last_rx_msg_type = mtype; ctx->last_rx_bus = bus;
        if (bus != FASTCHG_BUS_CC) { ctx->dpdm_rx_cnt++; }
    }
    if (ctx->wire_obs_cb) {
        fastchg_wire_msg_t wm;
        wm.timestamp_ms = api_now_ms(ctx);
        wm.dir = dir; wm.bus = bus; wm.proto = proto; wm.sop = sop;
        wm.msg_type = mtype; wm.is_extended = is_ext; wm.header = hdr;
        wm.len = raw ? len : 0u; wm.payload = raw;
        ((fastchg_wire_observer_fn)ctx->wire_obs_cb)(ctx->wire_obs_ctx, &wm);
    }
}

#if FASTCHG_ENABLE_PD
static void api_pd_wire_tap_bridge(void *user_ctx, bool is_tx, fastchg_sop_t sop,
                                   uint16_t hdr, const uint8_t *raw, uint16_t len) {
    fastchg_ctx_t *ctx = (fastchg_ctx_t *)user_ctx;
    if (!ctx) { return; }
    api_emit_wire(ctx, is_tx ? FASTCHG_DIR_TX : FASTCHG_DIR_RX, FASTCHG_BUS_CC,
                  (uint8_t)pd_pe_active_proto(&ctx->pe), (uint8_t)sop,
                  pd_hdr_type(hdr), pd_hdr_ext(hdr) != 0u, hdr, raw, len);
}
#endif

#else
#define api_emit_wire(ctx, dir, bus, proto, sop, mtype, is_ext, hdr, payload, len) ((void)0)
#endif

void fastchg_api_set_observer(fastchg_ctx_t *ctx, const fastchg_observer_t *obs) {
#if !FASTCHG_ENABLE_WIRE_OBSERVER
    (void)ctx; (void)obs;
#else
    if (!ctx) { return; }
    if (obs && obs->on_wire_msg) {
        ctx->wire_obs_cb = (void (*)(void *, const void *))obs->on_wire_msg;
        ctx->wire_obs_ctx = obs->user_ctx;
#if FASTCHG_ENABLE_PD
        pd_prl_set_wire_tap(&ctx->pe.prl, api_pd_wire_tap_bridge, ctx);
#endif
    } else {
        ctx->wire_obs_cb = NULL;
        ctx->wire_obs_ctx = NULL;
#if FASTCHG_ENABLE_PD
        pd_prl_set_wire_tap(&ctx->pe.prl, NULL, NULL);
#endif
    }
#endif
}

fastchg_err_t fastchg_api_get_session_info(const fastchg_ctx_t *ctx, fastchg_session_info_t *out) {
    if (!ctx || !out) { return FASTCHG_ERR_INVALID_ARG; }
    memset(out, 0, sizeof(*out));
    out->limits = ctx->limits;
    out->active_locks = ctx->interlock.active_locks;
    out->interlock_violations = ctx->interlock.violation_count;
    out->active_arena_owner = ctx->interlock.arena_owner;

#if FASTCHG_ENABLE_PD
    out->attached = ctx->pe.typec.attached;
    out->power_role = ctx->pe.prl.prole;
    out->data_role = ctx->pe.prl.drole;
    out->cc_polarity = ctx->pe.typec.polarity;
    out->rp_detected = ctx->pe.typec.rp_detected;
    out->explicit_contract = (ctx->pe.flags & PE_FLAG_CONTRACT) != 0u;
    out->epr_active = (ctx->pe.flags & PE_FLAG_EPR) != 0u;
    out->pps_active = (ctx->pe.flags & PE_FLAG_PPS) != 0u;
    out->avs_active = (ctx->pe.flags & PE_FLAG_AVS) != 0u;
    out->vconn_on = (ctx->pe.flags & PE_FLAG_VCONN) != 0u;
    out->active_pdo_pos = ctx->pe.active_pdo_pos;
    out->requested_mv = ctx->pe.req_mv; out->requested_ma = ctx->pe.req_ma;
    out->contract_mv = ctx->pe.contract_mv; out->contract_ma = ctx->pe.contract_ma;
    out->contract_mw = ((uint32_t)ctx->pe.contract_mv * ctx->pe.contract_ma) / 1000u;
    out->last_rdo_sent = ctx->pe.last_rdo; out->last_rdo_pdo = ctx->pe.last_rdo_pdo;
    out->last_enter_usb_eudo = ctx->pe.last_enter_usb_eudo;
    out->peer = ctx->pe.ext.peer_info;
#if FASTCHG_ENABLE_PD_EMARKER
    out->cable = ctx->pe.cable;
#endif
    out->active_proto = pd_pe_active_proto(&ctx->pe);
#endif

#if FASTCHG_ENABLE_DPDM
    if (out->active_proto == FASTCHG_PROTO_NONE ||
        (ctx->dpdm.active_proto != FASTCHG_PROTO_NONE && !out->explicit_contract)) {
        out->active_proto = (fastchg_proto_t)ctx->dpdm.active_proto;
        out->requested_mv = ctx->dpdm.target_mv; out->requested_ma = ctx->dpdm.target_ma;
        out->contract_mv = ctx->dpdm.current_mv; out->contract_ma = ctx->dpdm.current_ma;
        out->contract_mw = ((uint32_t)ctx->dpdm.current_mv * ctx->dpdm.current_ma) / 1000u;
    }
#endif

#if FASTCHG_ENABLE_XIAOMI
    if (ctx->interlock.arena_owner == FASTCHG_ARENA_XIAOMI && ctx->vendor_arena.xiaomi.authenticated) {
        out->active_proto = FASTCHG_PROTO_XIAOMI_VDM;
        out->requested_mv = ctx->vendor_arena.xiaomi.req_mv; out->requested_ma = ctx->vendor_arena.xiaomi.req_ma;
        out->contract_mv = out->requested_mv; out->contract_ma = out->requested_ma;
        out->contract_mw = ((uint32_t)out->contract_mv * out->contract_ma) / 1000u;
    }
#endif
#if FASTCHG_ENABLE_VOOC
    if (ctx->interlock.arena_owner == FASTCHG_ARENA_VOOC && ctx->vendor_arena.vooc.authenticated) {
        out->active_proto = ctx->vendor_arena.vooc.is_supervooc ? FASTCHG_PROTO_OPPO_SUPERVOOC : FASTCHG_PROTO_OPPO_VOOC;
        out->requested_mv = ctx->vendor_arena.vooc.req_mv; out->requested_ma = ctx->vendor_arena.vooc.req_ma;
        out->contract_mv = out->requested_mv; out->contract_ma = out->requested_ma;
        out->contract_mw = ((uint32_t)out->contract_mv * out->contract_ma) / 1000u;
    }
#endif
#if FASTCHG_ENABLE_VIVO
    if (ctx->interlock.arena_owner == FASTCHG_ARENA_VIVO && ctx->vendor_arena.vivo.authenticated) {
        out->active_proto = FASTCHG_PROTO_VIVO_FC;
        out->requested_mv = ctx->vendor_arena.vivo.req_mv; out->requested_ma = ctx->vendor_arena.vivo.req_ma;
        out->contract_mv = out->requested_mv; out->contract_ma = out->requested_ma;
        out->contract_mw = ((uint32_t)out->contract_mv * out->contract_ma) / 1000u;
    }
#endif
#if FASTCHG_ENABLE_SCP
    if (ctx->interlock.arena_owner == FASTCHG_ARENA_SCP && ctx->vendor_arena.scp.authenticated) {
        out->active_proto = FASTCHG_PROTO_HUAWEI_SCP;
        out->requested_mv = ctx->vendor_arena.scp.req_mv; out->requested_ma = ctx->vendor_arena.scp.req_ma;
        out->contract_mv = out->requested_mv; out->contract_ma = out->requested_ma;
        out->contract_mw = ((uint32_t)out->contract_mv * out->contract_ma) / 1000u;
    }
#endif
    return FASTCHG_OK;
}

fastchg_err_t fastchg_api_get_txrx_stats(const fastchg_ctx_t *ctx, fastchg_txrx_stats_t *out) {
    if (!ctx || !out) { return FASTCHG_ERR_INVALID_ARG; }
    memset(out, 0, sizeof(*out));
#if FASTCHG_ENABLE_PD
    out->pd_tx_ok = ctx->pe.prl.stat_tx_ok; out->pd_tx_retries = ctx->pe.prl.stat_tx_retry;
    out->pd_rx_ok = ctx->pe.prl.stat_rx_ok; out->pd_rx_err = ctx->pe.prl.stat_rx_err;
#if FASTCHG_ENABLE_PD_SOURCE
    out->src_re_adv_count = ctx->pe.src_re_adv_count;
#endif
#endif
#if FASTCHG_ENABLE_WIRE_OBSERVER
    out->dpdm_tx_cnt = ctx->dpdm_tx_cnt; out->dpdm_rx_cnt = ctx->dpdm_rx_cnt;
    out->last_tx_header = ctx->last_tx_header; out->last_tx_len = ctx->last_tx_len;
    out->last_tx_sop = ctx->last_tx_sop; out->last_tx_msg_type = ctx->last_tx_msg_type; out->last_tx_bus = ctx->last_tx_bus;
    out->last_rx_header = ctx->last_rx_header; out->last_rx_len = ctx->last_rx_len;
    out->last_rx_sop = ctx->last_rx_sop; out->last_rx_msg_type = ctx->last_rx_msg_type; out->last_rx_bus = ctx->last_rx_bus;
#endif
    return FASTCHG_OK;
}

#if FASTCHG_ENABLE_PD
static void pdo_to_profile(const fastchg_pdo_info_t *p, fastchg_power_profile_t *out) {
    memset(out, 0, sizeof(*out));
    out->slot_idx = p->pos;
    out->min_mv = p->min_mv; out->max_mv = p->max_mv; out->max_ma = p->max_ma;
    out->max_mw = (uint32_t)p->pdp_w * 1000u;
    if ((p->flags & FASTCHG_PDO_FLAG_EPR) != 0u || p->max_mv > 20000u) { out->flags |= FASTCHG_PROF_FLAG_EPR; }
    if (p->max_ma > 3000u) { out->flags |= FASTCHG_PROF_FLAG_CBL_5A; }
    if (p->kind == FASTCHG_PDO_FIXED) {
        out->kind = FASTCHG_PROF_FIXED;
        out->proto = (p->max_mv > 20000u) ? FASTCHG_PROTO_PD_3_1_EPR : FASTCHG_PROTO_PD_3_0;
    } else if (p->kind == FASTCHG_PDO_SPR_PPS) {
        out->kind = FASTCHG_PROF_PPS; out->proto = FASTCHG_PROTO_PPS;
        out->step_mv = 20u; out->step_ma = 50u;
    } else if (p->kind == FASTCHG_PDO_SPR_AVS) {
        out->kind = FASTCHG_PROF_SPR_AVS; out->proto = FASTCHG_PROTO_PD_3_3_AVS;
        out->step_mv = 100u; out->step_ma = 50u;
    } else if (p->kind == FASTCHG_PDO_EPR_AVS) {
        out->kind = FASTCHG_PROF_EPR_AVS; out->proto = FASTCHG_PROTO_PD_3_3_AVS;
        out->step_mv = 100u; out->step_ma = 50u;
    } else if (p->kind == FASTCHG_PDO_BATTERY) {
        out->kind = FASTCHG_PROF_BATTERY; out->proto = FASTCHG_PROTO_PD_3_0;
    } else {
        out->kind = FASTCHG_PROF_VARIABLE; out->proto = FASTCHG_PROTO_PD_3_0;
    }
}
#endif

/* Unified protocol-agnostic query of ALL fixed & programmable profiles from connected charger */
fastchg_err_t fastchg_api_get_peer_profiles(const fastchg_ctx_t *ctx, fastchg_power_profile_t *out_list,
                                            uint8_t max_count, uint8_t *out_count) {
    uint8_t cnt = 0u, i;
    if (!ctx || !out_list || !out_count) { return FASTCHG_ERR_INVALID_ARG; }

#if FASTCHG_ENABLE_PD
    for (i = 0; i < ctx->pe.peer_pdo_count && cnt < max_count; ++i) {
        if (ctx->pe.peer_pdos[i].raw == 0u) { continue; }
        pdo_to_profile(&ctx->pe.peer_pdos[i], &out_list[cnt++]);
    }
#endif

#if FASTCHG_ENABLE_UFCS
    if (ctx->dpdm.state == DPDM_STATE_UFCS_ACTIVE) {
        for (i = 0; i < ctx->dpdm.ov.ufcs.cap_count && cnt < max_count; ++i) {
            const fastchg_ufcs_cap_t *c = &ctx->dpdm.ov.ufcs.caps[i];
            fastchg_power_profile_t *dst = &out_list[cnt++];
            memset(dst, 0, sizeof(*dst));
            dst->slot_idx = c->mode_idx;
            dst->proto = ctx->dpdm.active_proto;
            dst->kind = FASTCHG_PROF_UFCS;
            dst->min_mv = c->min_mv; dst->max_mv = c->max_mv;
            dst->min_ma = c->min_ma; dst->max_ma = c->max_ma;
            dst->step_mv = c->step_mv; dst->step_ma = c->step_ma;
            dst->max_mw = ((uint32_t)c->max_mv * c->max_ma) / 1000u;
            if (dst->max_mw > 40000u) { dst->flags |= FASTCHG_PROF_FLAG_AUTH; }
        }
    }
#endif

#if FASTCHG_ENABLE_DPDM
    if (ctx->dpdm.active_proto != FASTCHG_PROTO_NONE &&
        ctx->dpdm.active_proto != FASTCHG_PROTO_UFCS_1_0 &&
        ctx->dpdm.active_proto != FASTCHG_PROTO_UFCS_2_0 && cnt < max_count) {
        fastchg_power_profile_t *dst = &out_list[cnt++];
        memset(dst, 0, sizeof(*dst));
        dst->slot_idx = 1u;
        dst->proto = ctx->dpdm.active_proto;
        if (ctx->dpdm.active_proto == FASTCHG_PROTO_QC3_0 || ctx->dpdm.active_proto == FASTCHG_PROTO_QC3_PLUS) {
            dst->kind = FASTCHG_PROF_QC3; dst->min_mv = 3600u; dst->max_mv = 20000u; dst->max_ma = 3000u;
            dst->step_mv = (ctx->dpdm.active_proto == FASTCHG_PROTO_QC3_PLUS) ? 20u : 200u;
        } else {
            dst->kind = FASTCHG_PROF_FIXED;
            dst->min_mv = ctx->dpdm.current_mv; dst->max_mv = ctx->dpdm.current_mv;
            dst->max_ma = ctx->dpdm.current_ma;
        }
        dst->max_mw = ((uint32_t)dst->max_mv * dst->max_ma) / 1000u;
    }
#endif

#if FASTCHG_ENABLE_XIAOMI
    if (ctx->interlock.arena_owner == FASTCHG_ARENA_XIAOMI && ctx->vendor_arena.xiaomi.authenticated && cnt < max_count) {
        fastchg_power_profile_t *dst = &out_list[cnt++];
        memset(dst, 0, sizeof(*dst));
        dst->slot_idx = 1u; dst->proto = FASTCHG_PROTO_XIAOMI_VDM; dst->kind = FASTCHG_PROF_VENDOR;
        dst->flags = FASTCHG_PROF_FLAG_AUTH; dst->min_mv = 5000u;
        dst->max_mv = ctx->vendor_arena.xiaomi.max_mv; dst->max_ma = ctx->vendor_arena.xiaomi.max_ma;
        dst->step_mv = 20u; dst->step_ma = 50u;
        dst->max_mw = ((uint32_t)dst->max_mv * dst->max_ma) / 1000u;
    }
#endif
#if FASTCHG_ENABLE_VOOC
    if (ctx->interlock.arena_owner == FASTCHG_ARENA_VOOC && ctx->vendor_arena.vooc.authenticated && cnt < max_count) {
        fastchg_power_profile_t *dst = &out_list[cnt++];
        memset(dst, 0, sizeof(*dst));
        dst->slot_idx = 1u;
        dst->proto = ctx->vendor_arena.vooc.is_supervooc ? FASTCHG_PROTO_OPPO_SUPERVOOC : FASTCHG_PROTO_OPPO_VOOC;
        dst->kind = FASTCHG_PROF_VENDOR; dst->flags = FASTCHG_PROF_FLAG_AUTH;
        dst->min_mv = 4500u; dst->max_mv = ctx->vendor_arena.vooc.max_mv; dst->max_ma = ctx->vendor_arena.vooc.max_ma;
        dst->max_mw = ((uint32_t)dst->max_mv * dst->max_ma) / 1000u;
    }
#endif
#if FASTCHG_ENABLE_VIVO
    if (ctx->interlock.arena_owner == FASTCHG_ARENA_VIVO && ctx->vendor_arena.vivo.authenticated && cnt < max_count) {
        fastchg_power_profile_t *dst = &out_list[cnt++];
        memset(dst, 0, sizeof(*dst));
        dst->slot_idx = 1u; dst->proto = FASTCHG_PROTO_VIVO_FC;
        dst->kind = FASTCHG_PROF_VENDOR; dst->flags = FASTCHG_PROF_FLAG_AUTH;
        dst->min_mv = 5000u; dst->max_mv = ctx->vendor_arena.vivo.max_mv; dst->max_ma = ctx->vendor_arena.vivo.max_ma;
        dst->max_mw = ((uint32_t)dst->max_mv * dst->max_ma) / 1000u;
    }
#endif
#if FASTCHG_ENABLE_SCP
    if (ctx->interlock.arena_owner == FASTCHG_ARENA_SCP && ctx->vendor_arena.scp.authenticated && cnt < max_count) {
        fastchg_power_profile_t *dst = &out_list[cnt++];
        memset(dst, 0, sizeof(*dst));
        dst->slot_idx = 1u; dst->proto = FASTCHG_PROTO_HUAWEI_SCP;
        dst->kind = FASTCHG_PROF_VENDOR; dst->flags = FASTCHG_PROF_FLAG_AUTH;
        dst->min_mv = 3400u; dst->max_mv = ctx->vendor_arena.scp.max_mv; dst->max_ma = ctx->vendor_arena.scp.max_ma;
        dst->max_mw = ((uint32_t)dst->max_mv * dst->max_ma) / 1000u;
    }
#endif
    (void)i;
    *out_count = cnt;
    return FASTCHG_OK;
}

/* Unified readback of ALL locally advertised Source fixed & programmable profiles */
fastchg_err_t fastchg_api_get_local_profiles(const fastchg_ctx_t *ctx, fastchg_power_profile_t *out_list,
                                             uint8_t max_count, uint8_t *out_count) {
    uint8_t cnt = 0u, i;
    if (!ctx || !out_list || !out_count) { return FASTCHG_ERR_INVALID_ARG; }
#if FASTCHG_ENABLE_PD && FASTCHG_ENABLE_PD_SOURCE
    for (i = 0; i < ctx->pe.src_pdo_count && cnt < max_count; ++i) {
        fastchg_pdo_info_t dec;
        if (ctx->pe.src_pdos[i] == 0u) { continue; }
        pd_decode_pdo((uint8_t)(i + 1u), ctx->pe.src_pdos[i], &dec);
        pdo_to_profile(&dec, &out_list[cnt++]);
    }
#endif
    (void)i; (void)max_count;
    *out_count = cnt;
    return FASTCHG_OK;
}

fastchg_err_t fastchg_api_request_profile(fastchg_ctx_t *ctx, const fastchg_power_profile_t *prof,
                                          uint32_t target_mv, uint32_t target_ma) {
    if (!ctx || !prof) { return FASTCHG_ERR_INVALID_ARG; }
    if (target_mv == 0u) { target_mv = prof->max_mv; }
    if (target_ma == 0u) { target_ma = prof->max_ma; }
    switch ((fastchg_profile_kind_t)prof->kind) {
        case FASTCHG_PROF_FIXED:
#if FASTCHG_ENABLE_QC
            if (prof->proto == FASTCHG_PROTO_QC2_0) { return dpdm_sink_qc2_set_mv(&ctx->dpdm, target_mv); }
#endif
#if FASTCHG_ENABLE_AFC_FCP
            if (prof->proto == FASTCHG_PROTO_AFC) { return dpdm_sink_afc_request(&ctx->dpdm, target_mv); }
            if (prof->proto == FASTCHG_PROTO_FCP) { return dpdm_sink_fcp_request(&ctx->dpdm, target_mv); }
#endif
#if FASTCHG_ENABLE_MTK_PE
            if (prof->proto == FASTCHG_PROTO_MTK_PE_1_1) { return dpdm_sink_mtk_pe_request(&ctx->dpdm, target_mv, false); }
            if (prof->proto == FASTCHG_PROTO_MTK_PE_2_0) { return dpdm_sink_mtk_pe_request(&ctx->dpdm, target_mv, true); }
#endif
#if FASTCHG_ENABLE_PD
            if (prof->proto >= FASTCHG_PROTO_PD_2_0 && prof->proto <= FASTCHG_PROTO_SAMSUNG_SFC2) {
                return pd_pe_request_power(&ctx->pe, target_mv, target_ma);
            }
#endif
            return FASTCHG_ERR_NO_SUPPORT;
#if FASTCHG_ENABLE_PD
        case FASTCHG_PROF_PPS:
        case FASTCHG_PROF_SPR_AVS:
        case FASTCHG_PROF_EPR_AVS:
        case FASTCHG_PROF_VARIABLE:
            return pd_pe_request_power(&ctx->pe, target_mv, target_ma);
        case FASTCHG_PROF_BATTERY:
            return fastchg_api_pd_request_battery_mw(ctx, prof->slot_idx, (uint32_t)(((uint64_t)target_mv * (uint64_t)target_ma) / 1000u), prof->max_mw);
#endif
#if FASTCHG_ENABLE_UFCS
        case FASTCHG_PROF_UFCS:
            return dpdm_sink_ufcs_request(&ctx->dpdm, target_mv, target_ma);
#endif
#if FASTCHG_ENABLE_QC
        case FASTCHG_PROF_QC3:
            return dpdm_sink_qc3_set_mv(&ctx->dpdm, target_mv, prof->step_mv <= 50u);
#endif
        case FASTCHG_PROF_VENDOR:
            return fastchg_dynamic_adjust(ctx, target_mv, target_ma, 0u, 0u);
        default:
            return FASTCHG_ERR_NO_SUPPORT;
    }
}

/* Unified Source-Mode Broadcast API: synchronizes PD SPR/EPR/PPS/AVS + UFCS + D+/D- legacy */
fastchg_err_t fastchg_api_source_advertise(fastchg_ctx_t *ctx, const fastchg_broadcast_cfg_t *cfg) {
    fastchg_err_t err = FASTCHG_OK;
    if (!ctx || !cfg) { return FASTCHG_ERR_INVALID_ARG; }
    if (fastchg_interlock_has(&ctx->interlock, FASTCHG_LOCK_FAULT_OVP)) { return FASTCHG_ERR_INTERLOCK; }

#if FASTCHG_ENABLE_DPDM
    if (cfg->dpdm_adv != FASTCHG_PROTO_NONE) {
        if (dpdm_source_start(&ctx->dpdm, cfg->dpdm_adv) == FASTCHG_OK) {
            api_emit_wire(ctx, FASTCHG_DIR_TX, FASTCHG_BUS_DPDM, (uint8_t)cfg->dpdm_adv, 0u, 0x01u, false, 0u, NULL, 0u);
        }
    }
#if FASTCHG_ENABLE_UFCS
    if (cfg->enable_ufcs_src && ctx->dpdm.state == DPDM_STATE_SRC_UFCS_ACTIVE) {
        uint32_t mv = (cfg->budget_mw >= 36000u) ? 11000u : 9000u;
        uint32_t ma = (uint32_t)(((uint64_t)cfg->budget_mw * 1000u) / mv);
        if (dpdm_source_ufcs_push_power_change(&ctx->dpdm, mv, ma) == FASTCHG_OK) {
#if FASTCHG_ENABLE_WIRE_OBSERVER
            uint8_t pwr_pl[4];
            pwr_pl[0] = (uint8_t)((mv / 10u) >> 8); pwr_pl[1] = (uint8_t)((mv / 10u) & 0xFFu);
            pwr_pl[2] = (uint8_t)((ma / 10u) >> 8); pwr_pl[3] = (uint8_t)((ma / 10u) & 0xFFu);
            api_emit_wire(ctx, FASTCHG_DIR_TX, FASTCHG_BUS_DPDM, FASTCHG_PROTO_UFCS_2_0, 0u, UFCS_DATA_POWER_CHANGE, false, 0u, pwr_pl, 4u);
#endif
        }
    }
#endif
#endif
#if FASTCHG_ENABLE_PD && FASTCHG_ENABLE_PD_SOURCE
    if (cfg->fixed_count > 0u) {
        uint32_t pdos[7];
        uint8_t n = (cfg->fixed_count > 7u) ? 7u : cfg->fixed_count;
        uint8_t i;
        uint32_t max_ma = (ctx->limits.source_max_ma > 0u) ? ctx->limits.source_max_ma : 5000u;
#if FASTCHG_ENABLE_PD_EPR
        uint32_t epr_bit = (cfg->enable_epr && cfg->budget_mw >= 140000u) ? (1u << 23) : 0u;
#else
        uint32_t epr_bit = 0u;
#endif
        for (i = 0; i < n; ++i) {
            uint32_t mv = cfg->fixed_mv[i], ma = cfg->fixed_ma[i];
            if (ctx->limits.source_max_mv > 0u && mv > ctx->limits.source_max_mv) { mv = ctx->limits.source_max_mv; }
            if (ma > max_ma) { ma = max_ma; }
            if (ctx->limits.source_max_mw > 0u && mv > 0u && (((uint64_t)mv * (uint64_t)ma) / 1000u) > ctx->limits.source_max_mw) { ma = (uint32_t)(((uint64_t)ctx->limits.source_max_mw * 1000u) / mv); }
            pdos[i] = pd_pdo_fixed(mv, ma, (i == 0u) ? (epr_bit | (1u << 29) | (1u << 26)) : 0u);
        }
#if FASTCHG_ENABLE_PD_PPS
        if (cfg->enable_pps && n < 7u) {
            uint32_t pps_ma = (max_ma > 5000u) ? 5000u : max_ma;
            uint32_t pps_mv = (ctx->limits.source_max_mv > 0u && ctx->limits.source_max_mv < 21000u)
                                  ? ctx->limits.source_max_mv : 21000u;
            pdos[n++] = pd_pdo_spr_pps(3300u, pps_mv, pps_ma, false);
        }
#endif
#if FASTCHG_ENABLE_PD_AVS
        if (cfg->enable_spr_avs && n < 7u) {
            uint32_t avs_lo = (max_ma < 3000u) ? max_ma : 3000u;
            uint32_t avs_hi = (max_ma > 5000u) ? 5000u : max_ma;
            pdos[n++] = pd_pdo_spr_avs(avs_lo, avs_hi);
        }
#endif
#if FASTCHG_ENABLE_PD_EPR
        if (cfg->enable_epr && cfg->budget_mw >= 140000u && (ctx->pe.flags & PE_FLAG_EPR) != 0u) {
            err = pd_pe_source_broadcast_epr_caps(&ctx->pe, cfg->budget_mw);
            if (err == FASTCHG_ERR_BUSY) {
                ctx->pe.deferred_epr_budget_mw = cfg->budget_mw;
                ctx->pe.deferred_tx_flags |= PE_DEFER_EPR_SRC_CAPS;
                err = FASTCHG_OK;
            }
        } else {
            if ((!cfg->enable_epr || cfg->budget_mw < 140000u) && (ctx->pe.flags & PE_FLAG_EPR) != 0u) { (void)pd_pe_exit_epr(&ctx->pe); }
            err = pd_pe_source_set_pdos(&ctx->pe, pdos, n);
        }
#else
        err = pd_pe_source_set_pdos(&ctx->pe, pdos, n);
#endif
    } else if (cfg->enable_epr && cfg->budget_mw >= 140000u) {
#if FASTCHG_ENABLE_PD_EPR
        if ((ctx->pe.flags & PE_FLAG_EPR) != 0u) {
            err = pd_pe_source_broadcast_epr_caps(&ctx->pe, cfg->budget_mw);
        } else {
            err = pd_pe_source_update_power_budget(&ctx->pe, cfg->budget_mw, cfg->enable_pps, cfg->enable_spr_avs);
        }
#else
        err = pd_pe_source_update_power_budget(&ctx->pe, cfg->budget_mw, cfg->enable_pps, cfg->enable_spr_avs);
#endif
    } else if (cfg->budget_mw >= 5000u) {
#if FASTCHG_ENABLE_PD_EPR
        if ((ctx->pe.flags & PE_FLAG_EPR) != 0u) { (void)pd_pe_exit_epr(&ctx->pe); }
#endif
        err = pd_pe_source_update_power_budget(&ctx->pe, cfg->budget_mw, cfg->enable_pps, cfg->enable_spr_avs);
    }
#endif

    return err;
}

/* Extensible Custom Protocol Plugin Registration */
#if FASTCHG_ENABLE_PLUGIN_API
fastchg_err_t fastchg_api_register_plugin(fastchg_ctx_t *ctx, const fastchg_plugin_t *plugin) {
    if (!ctx || !plugin || !plugin->start || !plugin->set_vi) { return FASTCHG_ERR_INVALID_ARG; }
    if (ctx->ext_plugin && ctx->ext_plugin_active) {
        const fastchg_plugin_t *old = (const fastchg_plugin_t *)ctx->ext_plugin;
        if (old->stop) { old->stop(old->plugin_ctx, ctx); }
    }
    ctx->ext_plugin = plugin;
    ctx->ext_plugin_active = false;
    return FASTCHG_OK;
}

fastchg_err_t fastchg_api_plugin_start(fastchg_ctx_t *ctx) {
    const fastchg_plugin_t *p;
    fastchg_err_t err;
    if (!ctx) { return FASTCHG_ERR_INVALID_ARG; }
    if (!ctx->initialized || !ctx->ext_plugin) { return FASTCHG_ERR_NOT_READY; }
    if (fastchg_interlock_has(&ctx->interlock, FASTCHG_LOCK_FAULT_OVP)) { return FASTCHG_ERR_INTERLOCK; }
    p = (const fastchg_plugin_t *)ctx->ext_plugin;
    err = p->start(p->plugin_ctx, ctx, api_now_ms(ctx));
    ctx->ext_plugin_active = (err == FASTCHG_OK);
    return err;
}

fastchg_err_t fastchg_api_plugin_set_vi(fastchg_ctx_t *ctx, uint32_t mv, uint32_t ma) {
    const fastchg_plugin_t *p;
    if (!ctx) { return FASTCHG_ERR_INVALID_ARG; }
    if (!ctx->initialized || !ctx->ext_plugin || !ctx->ext_plugin_active) { return FASTCHG_ERR_NOT_READY; }
    if (fastchg_interlock_has(&ctx->interlock, FASTCHG_LOCK_FAULT_OVP)) { return FASTCHG_ERR_INTERLOCK; }
    fastchg_clamp_sink_vi(&ctx->limits, &mv, &ma);
    p = (const fastchg_plugin_t *)ctx->ext_plugin;
    return p->set_vi(p->plugin_ctx, ctx, mv, ma);
}

void fastchg_api_plugin_stop(fastchg_ctx_t *ctx) {
    const fastchg_plugin_t *p;
    if (!ctx || !ctx->ext_plugin) { return; }
    p = (const fastchg_plugin_t *)ctx->ext_plugin;
    if (ctx->ext_plugin_active && p->stop) { p->stop(p->plugin_ctx, ctx); }
    ctx->ext_plugin_active = false;
    ctx->ext_plugin = NULL;
}
#else
fastchg_err_t fastchg_api_register_plugin(fastchg_ctx_t *ctx, const fastchg_plugin_t *plugin) { (void)ctx; (void)plugin; return FASTCHG_ERR_NO_SUPPORT; }
fastchg_err_t fastchg_api_plugin_start(fastchg_ctx_t *ctx) { (void)ctx; return FASTCHG_ERR_NO_SUPPORT; }
fastchg_err_t fastchg_api_plugin_set_vi(fastchg_ctx_t *ctx, uint32_t mv, uint32_t ma) { (void)ctx; (void)mv; (void)ma; return FASTCHG_ERR_NO_SUPPORT; }
void fastchg_api_plugin_stop(fastchg_ctx_t *ctx) { (void)ctx; }
#endif

fastchg_err_t fastchg_api_source_set_power_budget(fastchg_ctx_t *ctx, uint32_t max_mw, uint8_t active_slots_mask) {
    return fastchg_source_set_power_budget(ctx, max_mw, active_slots_mask);
}
fastchg_err_t fastchg_api_set_limits(fastchg_ctx_t *ctx, const fastchg_limits_t *limits) { return fastchg_set_limits(ctx, limits); }
fastchg_err_t fastchg_api_get_limits(const fastchg_ctx_t *ctx, fastchg_limits_t *out) { return fastchg_get_limits(ctx, out); }
fastchg_err_t fastchg_api_dynamic_adjust(fastchg_ctx_t *ctx, uint32_t target_mv, uint32_t target_ma, uint16_t step_mv, uint16_t interval_ms) {
    return fastchg_dynamic_adjust(ctx, target_mv, target_ma, step_mv, interval_ms);
}
fastchg_err_t fastchg_api_set_fault_latch(fastchg_ctx_t *ctx, bool latched) {
    if (!ctx) { return FASTCHG_ERR_INVALID_ARG; }
    if (latched) { fastchg_interlock_set(&ctx->interlock, FASTCHG_LOCK_FAULT_OVP); }
    else { fastchg_interlock_clear(&ctx->interlock, FASTCHG_LOCK_FAULT_OVP); }
    return FASTCHG_OK;
}
fastchg_err_t fastchg_api_switch_mux_to_hub(fastchg_ctx_t *ctx) { return fastchg_switch_mux_to_hub(ctx); }

#if FASTCHG_ENABLE_PD
fastchg_err_t fastchg_api_pd_request(fastchg_ctx_t *ctx, uint32_t mv, uint32_t ma) { return ctx ? pd_pe_request_power(&ctx->pe, mv, ma) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_request_battery_mw(fastchg_ctx_t *ctx, uint8_t pdo_pos, uint32_t op_mw, uint32_t max_mw) {
    uint32_t rdo, est_ma;
    const fastchg_pdo_info_t *p;
    fastchg_err_t err;
    if (!ctx || !ctx->initialized || pdo_pos == 0u || pdo_pos > ctx->pe.peer_pdo_count || pdo_pos > FASTCHG_MAX_PDOS) {
        return FASTCHG_ERR_INVALID_ARG;
    }
    if (ctx->pe.prl.prole != FASTCHG_ROLE_SINK) { return FASTCHG_ERR_NOT_READY; }
    p = &ctx->pe.peer_pdos[pdo_pos - 1u];
    if (p->kind != FASTCHG_PDO_BATTERY) { return FASTCHG_ERR_INVALID_ARG; }
    if (ctx->limits.sink_max_mv > 0u && p->max_mv > ctx->limits.sink_max_mv) { return FASTCHG_ERR_INVALID_ARG; }
    if (ctx->limits.sink_max_mw > 0u && op_mw > ctx->limits.sink_max_mw) { op_mw = ctx->limits.sink_max_mw; }
    if (ctx->limits.sink_max_mw > 0u && max_mw > ctx->limits.sink_max_mw) { max_mw = ctx->limits.sink_max_mw; }
    if (max_mw < op_mw) { max_mw = op_mw; }
    est_ma = (uint32_t)(((uint64_t)max_mw * 1000u) / (p->min_mv ? p->min_mv : 5000u));
#if FASTCHG_ENABLE_PD_EMARKER
    err = fastchg_interlock_check_pd_voltage(&ctx->interlock, p->max_mv, est_ma, &ctx->pe.cable);
#else
    err = fastchg_interlock_check_pd_voltage(&ctx->interlock, p->max_mv, est_ma, NULL);
#endif
    if (err != FASTCHG_OK) { return err; }
    rdo = pd_rdo_battery(pdo_pos, op_mw, max_mw, (ctx->pe.flags & PE_FLAG_EPR) != 0u);
#if FASTCHG_ENABLE_PD_EPR
    if ((ctx->pe.flags & PE_FLAG_EPR) != 0u) {
        uint32_t objs[2] = { rdo, p->raw };
        err = pd_prl_send_data(&ctx->pe.prl, FASTCHG_SOP, PD_DATA_EPR_REQUEST, objs, 2u);
    } else
#endif
    {
        err = pd_prl_send_data(&ctx->pe.prl, FASTCHG_SOP, PD_DATA_REQUEST, &rdo, 1u);
    }
    if (err == FASTCHG_OK) {
        ctx->pe.prev_req_flags = ctx->pe.flags;
        ctx->pe.prev_pdo_pos = ctx->pe.active_pdo_pos;
        ctx->pe.prev_req_mv = ctx->pe.req_mv;
        ctx->pe.prev_req_ma = ctx->pe.req_ma;
        ctx->pe.prev_rdo = ctx->pe.last_rdo;
        ctx->pe.prev_rdo_pdo = ctx->pe.last_rdo_pdo;
        ctx->pe.flags &= (uint8_t)(~(PE_FLAG_PPS | PE_FLAG_AVS));
        ctx->pe.req_mv = p->min_mv;
        ctx->pe.req_ma = (est_ma > 65535u) ? 65535u : (uint16_t)est_ma;
        ctx->pe.last_rdo = rdo; ctx->pe.last_rdo_pdo = p->raw; ctx->pe.active_pdo_pos = pdo_pos;
        ctx->pe.state = PE_SNK_SELECT_CAP; ctx->pe.state_ts_ms = api_now_ms(ctx);
    }
    return err;
}
fastchg_err_t fastchg_api_pd_dr_swap(fastchg_ctx_t *ctx) {
#if FASTCHG_ENABLE_PD_SWAP
    return ctx ? pd_pe_request_dr_swap(&ctx->pe) : FASTCHG_ERR_INVALID_ARG;
#else
    return ctx ? FASTCHG_ERR_NO_SUPPORT : FASTCHG_ERR_INVALID_ARG;
#endif
}
fastchg_err_t fastchg_api_pd_pr_swap(fastchg_ctx_t *ctx) {
#if FASTCHG_ENABLE_PD_SWAP && FASTCHG_ENABLE_PD_SINK && FASTCHG_ENABLE_PD_SOURCE
    return ctx ? pd_pe_request_pr_swap(&ctx->pe) : FASTCHG_ERR_INVALID_ARG;
#else
    return ctx ? FASTCHG_ERR_NO_SUPPORT : FASTCHG_ERR_INVALID_ARG;
#endif
}
fastchg_err_t fastchg_api_pd_vconn_swap(fastchg_ctx_t *ctx) {
#if FASTCHG_ENABLE_PD_SWAP
    return ctx ? pd_pe_request_vconn_swap(&ctx->pe) : FASTCHG_ERR_INVALID_ARG;
#else
    return ctx ? FASTCHG_ERR_NO_SUPPORT : FASTCHG_ERR_INVALID_ARG;
#endif
}
fastchg_err_t fastchg_api_pd_frs(fastchg_ctx_t *ctx) {
#if FASTCHG_ENABLE_PD_SWAP && FASTCHG_ENABLE_PD_SINK && FASTCHG_ENABLE_PD_SOURCE
    return ctx ? pd_pe_trigger_frs(&ctx->pe) : FASTCHG_ERR_INVALID_ARG;
#else
    return ctx ? FASTCHG_ERR_NO_SUPPORT : FASTCHG_ERR_INVALID_ARG;
#endif
}
fastchg_err_t fastchg_api_pd_soft_reset(fastchg_ctx_t *ctx) { return ctx ? pd_pe_send_soft_reset(&ctx->pe) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_hard_reset(fastchg_ctx_t *ctx) { return ctx ? pd_pe_send_hard_reset(&ctx->pe) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_cable_reset(fastchg_ctx_t *ctx) { return ctx ? pd_pe_send_cable_reset(&ctx->pe) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_data_reset(fastchg_ctx_t *ctx) { return ctx ? pd_pe_send_data_reset(&ctx->pe) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_gotomin(fastchg_ctx_t *ctx) { return ctx ? pd_pe_send_gotomin(&ctx->pe) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_ping(fastchg_ctx_t *ctx) { return ctx ? pd_prl_send_ctrl(&ctx->pe.prl, FASTCHG_SOP, PD_CTRL_PING) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_enter_usb(fastchg_ctx_t *ctx, uint32_t eudo) { return ctx ? pd_pe_send_enter_usb(&ctx->pe, eudo) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_bist_carrier(fastchg_ctx_t *ctx, bool enable) {
#if FASTCHG_ENABLE_PD_BIST
    uint32_t bdo = enable ? (5u << 28) : 0u;
    fastchg_err_t err = FASTCHG_OK;
    if (!ctx) { return FASTCHG_ERR_INVALID_ARG; }
    if (enable) {
        err = pd_prl_send_data(&ctx->pe.prl, FASTCHG_SOP, PD_DATA_BIST, &bdo, 1u);
        if (err != FASTCHG_OK) { return err; }
        /* Do not retry GoodCRC via pd_prl_tick() while UCPD is locked in continuous BIST Carrier Mode 2 */
        ctx->pe.prl.tx_in_flight = false;
        ctx->pe.prl.waiting_goodcrc = false;
    }
    if (ctx->pe.prl.ucpd && ctx->pe.prl.ucpd->set_bist_carrier) {
        err = ctx->pe.prl.ucpd->set_bist_carrier(ctx->pe.prl.ucpd->ctx, enable);
        if (err != FASTCHG_OK) { return err; }
    }
    ctx->pe.bist_active = enable;
    ctx->pe.bist_ts_ms = api_now_ms(ctx);
    return FASTCHG_OK;
#else
    (void)enable;
    return ctx ? FASTCHG_ERR_NO_SUPPORT : FASTCHG_ERR_INVALID_ARG;
#endif
}
fastchg_err_t fastchg_api_pd_set_sink_pdos(fastchg_ctx_t *ctx, const uint32_t *pdos, uint8_t count) { return ctx ? pd_pe_sink_set_pdos(&ctx->pe, pdos, count) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_send_svdm(fastchg_ctx_t *ctx, fastchg_sop_t sop, uint16_t svid, uint8_t obj_pos, uint8_t cmd) {
#if FASTCHG_ENABLE_PD_SVDM
    uint32_t hdr;
    if (!ctx) { return FASTCHG_ERR_INVALID_ARG; }
    hdr = pd_svdm_hdr(svid, 1u, obj_pos, PD_VDM_CMDTYPE_REQ, cmd);
    return pd_prl_send_data(&ctx->pe.prl, sop, PD_DATA_VDM, &hdr, 1u);
#else
    (void)sop; (void)svid; (void)obj_pos; (void)cmd;
    return ctx ? FASTCHG_ERR_NO_SUPPORT : FASTCHG_ERR_INVALID_ARG;
#endif
}
fastchg_err_t fastchg_api_pd_send_uvdm(fastchg_ctx_t *ctx, fastchg_sop_t sop, const uint32_t *vdos, uint8_t count) {
    return ctx ? pd_prl_send_data(&ctx->pe.prl, sop, PD_DATA_VDM, vdos, count) : FASTCHG_ERR_INVALID_ARG;
}
#if FASTCHG_ENABLE_PD_EPR
fastchg_err_t fastchg_api_pd_enter_epr(fastchg_ctx_t *ctx) { return ctx ? pd_pe_enter_epr(&ctx->pe) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_exit_epr(fastchg_ctx_t *ctx) { return ctx ? pd_pe_exit_epr(&ctx->pe) : FASTCHG_ERR_INVALID_ARG; }
#endif
#if FASTCHG_ENABLE_PD_EMARKER
fastchg_err_t fastchg_api_pd_query_emarker(fastchg_ctx_t *ctx, fastchg_sop_t sop) { return ctx ? pd_pe_probe_emarker(&ctx->pe, sop) : FASTCHG_ERR_INVALID_ARG; }
#endif
#if FASTCHG_ENABLE_PD_EXT_MSGS
fastchg_err_t fastchg_api_pd_query_peer_all(fastchg_ctx_t *ctx) { return ctx ? pd_pe_interrogate_peer(&ctx->pe) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_query_scedb(fastchg_ctx_t *ctx) { return ctx ? pd_ext_req_scedb(&ctx->pe.prl) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_query_skedb(fastchg_ctx_t *ctx) { return ctx ? pd_ext_req_skedb(&ctx->pe.prl) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_query_status(fastchg_ctx_t *ctx) { return ctx ? pd_ext_req_status(&ctx->pe.prl) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_query_pps_status(fastchg_ctx_t *ctx) { return ctx ? pd_ext_req_pps_status(&ctx->pe.prl) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_query_bat_cap(fastchg_ctx_t *ctx, uint8_t slot) { return ctx ? pd_ext_req_bat_cap(&ctx->pe.prl, slot) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_query_bat_status(fastchg_ctx_t *ctx, uint8_t slot) { return ctx ? pd_ext_req_bat_status(&ctx->pe.prl, slot) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_query_manuf_info(fastchg_ctx_t *ctx, fastchg_sop_t sop, uint8_t target, uint8_t ref) { return ctx ? pd_ext_req_manuf_info(&ctx->pe.prl, sop, target, ref) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_query_country_codes(fastchg_ctx_t *ctx) { return ctx ? pd_ext_req_country_codes(&ctx->pe.prl) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_query_country_info(fastchg_ctx_t *ctx, uint16_t alpha2_code) { return ctx ? pd_ext_req_country_info(&ctx->pe.prl, alpha2_code) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_query_source_info(fastchg_ctx_t *ctx) { return ctx ? pd_ext_req_source_info(&ctx->pe.prl) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_query_revision(fastchg_ctx_t *ctx, fastchg_sop_t sop) { return ctx ? pd_ext_req_revision(&ctx->pe.prl, sop) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_send_alert(fastchg_ctx_t *ctx, uint32_t ado_bits, uint8_t fixed_mask, uint8_t hotswap_mask) { return ctx ? pd_ext_send_alert(&ctx->pe.ext, &ctx->pe.prl, ado_bits, fixed_mask, hotswap_mask) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_send_vdedb(fastchg_ctx_t *ctx, uint32_t vdm_hdr, const uint8_t *payload, uint16_t len) { return ctx ? pd_ext_send_vdedb(&ctx->pe.prl, vdm_hdr, payload, len) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_send_security(fastchg_ctx_t *ctx, const uint8_t *data, uint16_t len) { return ctx ? pd_ext_send_security_req(&ctx->pe.prl, data, len) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_send_fw_update(fastchg_ctx_t *ctx, const uint8_t *data, uint16_t len) { return ctx ? pd_ext_send_fw_update_req(&ctx->pe.prl, data, len) : FASTCHG_ERR_INVALID_ARG; }
#endif
#if FASTCHG_ENABLE_PD_SOURCE
fastchg_err_t fastchg_api_pd_source_set_pdos(fastchg_ctx_t *ctx, const uint32_t *pdos, uint8_t count) { return ctx ? pd_pe_source_set_pdos(&ctx->pe, pdos, count) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_pd_source_update_budget(fastchg_ctx_t *ctx, uint32_t budget_mw, bool allow_pps, bool allow_spr_avs) { return ctx ? pd_pe_source_update_power_budget(&ctx->pe, budget_mw, allow_pps, allow_spr_avs) : FASTCHG_ERR_INVALID_ARG; }
#if FASTCHG_ENABLE_PD_EPR
fastchg_err_t fastchg_api_pd_source_broadcast_epr(fastchg_ctx_t *ctx, uint32_t budget_mw) { return ctx ? pd_pe_source_broadcast_epr_caps(&ctx->pe, budget_mw) : FASTCHG_ERR_INVALID_ARG; }
#endif
#endif
#endif

#if FASTCHG_ENABLE_DPDM
fastchg_err_t fastchg_api_dpdm_reset(fastchg_ctx_t *ctx) { if (!ctx) { return FASTCHG_ERR_INVALID_ARG; } dpdm_reset(&ctx->dpdm); return FASTCHG_OK; }
fastchg_err_t fastchg_api_dpdm_source_start(fastchg_ctx_t *ctx, fastchg_proto_t adv_proto) {
    fastchg_err_t err = ctx ? dpdm_source_start(&ctx->dpdm, adv_proto) : FASTCHG_ERR_INVALID_ARG;
    if (err == FASTCHG_OK) { api_emit_wire(ctx, FASTCHG_DIR_TX, FASTCHG_BUS_DPDM, (uint8_t)adv_proto, 0u, 0x01u, false, 0u, NULL, 0u); }
    return err;
}
#if FASTCHG_ENABLE_BC12_LEGACY
fastchg_err_t fastchg_api_bc12_detect(fastchg_ctx_t *ctx) { return ctx ? dpdm_sink_start_bc12(&ctx->dpdm) : FASTCHG_ERR_INVALID_ARG; }
#endif
#if FASTCHG_ENABLE_QC
fastchg_err_t fastchg_api_qc_start(fastchg_ctx_t *ctx) { return ctx ? dpdm_sink_start_qc(&ctx->dpdm) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_qc2_set_mv(fastchg_ctx_t *ctx, uint32_t mv) {
    fastchg_err_t err = ctx ? dpdm_sink_qc2_set_mv(&ctx->dpdm, mv) : FASTCHG_ERR_INVALID_ARG;
    if (err == FASTCHG_OK) { api_emit_wire(ctx, FASTCHG_DIR_TX, FASTCHG_BUS_DPDM, FASTCHG_PROTO_QC2_0, 0u, 0x02u, false, (uint16_t)mv, NULL, 0u); }
    return err;
}
fastchg_err_t fastchg_api_qc3_set_mv(fastchg_ctx_t *ctx, uint32_t mv, bool is_qc3_plus) {
    fastchg_err_t err = ctx ? dpdm_sink_qc3_set_mv(&ctx->dpdm, mv, is_qc3_plus) : FASTCHG_ERR_INVALID_ARG;
    if (err == FASTCHG_OK) { api_emit_wire(ctx, FASTCHG_DIR_TX, FASTCHG_BUS_DPDM, is_qc3_plus ? FASTCHG_PROTO_QC3_PLUS : FASTCHG_PROTO_QC3_0, 0u, 0x03u, false, (uint16_t)mv, NULL, 0u); }
    return err;
}
fastchg_err_t fastchg_api_qc_source_pulse(fastchg_ctx_t *ctx, bool inc, bool is_qc3_plus) {
    return ctx ? dpdm_source_on_qc_pulse(&ctx->dpdm, inc, is_qc3_plus) : FASTCHG_ERR_INVALID_ARG;
}
#endif
#if FASTCHG_ENABLE_UFCS
fastchg_err_t fastchg_api_ufcs_start(fastchg_ctx_t *ctx) {
    fastchg_err_t err = ctx ? dpdm_sink_ufcs_handshake(&ctx->dpdm) : FASTCHG_ERR_INVALID_ARG;
    if (err == FASTCHG_OK) { api_emit_wire(ctx, FASTCHG_DIR_RX, FASTCHG_BUS_DPDM, ctx->dpdm.active_proto, 0u, UFCS_DATA_OUT_CAP, false, 0u, NULL, 0u); }
    return err;
}
fastchg_err_t fastchg_api_ufcs_authenticate(fastchg_ctx_t *ctx) { return ctx ? dpdm_sink_ufcs_authenticate(&ctx->dpdm) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_ufcs_request(fastchg_ctx_t *ctx, uint32_t mv, uint32_t ma) {
    fastchg_err_t err = ctx ? dpdm_sink_ufcs_request(&ctx->dpdm, mv, ma) : FASTCHG_ERR_INVALID_ARG;
    if (err == FASTCHG_OK) {
#if FASTCHG_ENABLE_WIRE_OBSERVER
        uint8_t req_pl[4];
        req_pl[0] = (uint8_t)((mv / 10u) >> 8); req_pl[1] = (uint8_t)((mv / 10u) & 0xFFu);
        req_pl[2] = (uint8_t)((ma / 10u) >> 8); req_pl[3] = (uint8_t)((ma / 10u) & 0xFFu);
        api_emit_wire(ctx, FASTCHG_DIR_TX, FASTCHG_BUS_DPDM, ctx->dpdm.active_proto, 0u, UFCS_DATA_REQUEST, false, (uint16_t)mv, req_pl, 4u);
#endif
    }
    return err;
}
fastchg_err_t fastchg_api_ufcs_query_info(fastchg_ctx_t *ctx) { return ctx ? dpdm_sink_ufcs_query_info(&ctx->dpdm) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_ufcs_exit(fastchg_ctx_t *ctx) { return ctx ? dpdm_sink_ufcs_exit(&ctx->dpdm) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_ufcs_source_push_power_change(fastchg_ctx_t *ctx, uint32_t max_mv, uint32_t max_ma) {
    return ctx ? dpdm_source_ufcs_push_power_change(&ctx->dpdm, max_mv, max_ma) : FASTCHG_ERR_INVALID_ARG;
}
#endif
#if FASTCHG_ENABLE_AFC_FCP
fastchg_err_t fastchg_api_afc_set_mv(fastchg_ctx_t *ctx, uint32_t mv) { return ctx ? dpdm_sink_afc_request(&ctx->dpdm, mv) : FASTCHG_ERR_INVALID_ARG; }
fastchg_err_t fastchg_api_fcp_set_mv(fastchg_ctx_t *ctx, uint32_t mv) { return ctx ? dpdm_sink_fcp_request(&ctx->dpdm, mv) : FASTCHG_ERR_INVALID_ARG; }
#endif
#if FASTCHG_ENABLE_MTK_PE
fastchg_err_t fastchg_api_mtk_pe_set_mv(fastchg_ctx_t *ctx, uint32_t mv, bool pe20) {
    fastchg_err_t err = ctx ? dpdm_sink_mtk_pe_request(&ctx->dpdm, mv, pe20) : FASTCHG_ERR_INVALID_ARG;
    if (err == FASTCHG_OK) { api_emit_wire(ctx, FASTCHG_DIR_TX, FASTCHG_BUS_VBUS, pe20 ? FASTCHG_PROTO_MTK_PE_2_0 : FASTCHG_PROTO_MTK_PE_1_1, 0u, 0x01u, false, (uint16_t)mv, NULL, 0u); }
    return err;
}
#endif
#endif

#if FASTCHG_ENABLE_XIAOMI || FASTCHG_ENABLE_VOOC || FASTCHG_ENABLE_VIVO || FASTCHG_ENABLE_SCP
fastchg_err_t fastchg_api_vendor_start(fastchg_ctx_t *ctx, fastchg_proto_t vendor_proto) {
    fastchg_err_t err;
    uint32_t now;
    if (!ctx) { return FASTCHG_ERR_INVALID_ARG; }
    now = api_now_ms(ctx);
#if FASTCHG_ENABLE_XIAOMI
    if (vendor_proto == FASTCHG_PROTO_XIAOMI_VDM) {
        if ((err = fastchg_vendor_acquire(ctx, FASTCHG_ARENA_XIAOMI)) != FASTCHG_OK) { return err; }
        err = vendor_xiaomi_start(&ctx->vendor_arena.xiaomi, now);
        if (err != FASTCHG_OK) { fastchg_vendor_release(ctx); }
        return err;
    }
#endif
#if FASTCHG_ENABLE_VOOC
    if (vendor_proto == FASTCHG_PROTO_OPPO_VOOC
#if FASTCHG_ENABLE_VOOC_SUPERVOOC
        || vendor_proto == FASTCHG_PROTO_OPPO_SUPERVOOC
#endif
       ) {
        if ((err = fastchg_vendor_acquire(ctx, FASTCHG_ARENA_VOOC)) != FASTCHG_OK) { return err; }
        err = vendor_vooc_handshake(&ctx->vendor_arena.vooc, now);
        if (err != FASTCHG_OK) { fastchg_vendor_release(ctx); }
        return err;
    }
#endif
#if FASTCHG_ENABLE_VIVO
    if (vendor_proto == FASTCHG_PROTO_VIVO_FC) {
        if ((err = fastchg_vendor_acquire(ctx, FASTCHG_ARENA_VIVO)) != FASTCHG_OK) { return err; }
        err = vendor_vivo_handshake(&ctx->vendor_arena.vivo, now);
        if (err != FASTCHG_OK) { fastchg_vendor_release(ctx); }
        return err;
    }
#endif
#if FASTCHG_ENABLE_SCP
    if (vendor_proto == FASTCHG_PROTO_HUAWEI_SCP) {
        if ((err = fastchg_vendor_acquire(ctx, FASTCHG_ARENA_SCP)) != FASTCHG_OK) { return err; }
        err = vendor_scp_handshake(&ctx->vendor_arena.scp, now);
        if (err != FASTCHG_OK) { fastchg_vendor_release(ctx); }
        return err;
    }
#endif
    (void)now;
    return FASTCHG_ERR_NO_SUPPORT;
}

fastchg_err_t fastchg_api_vendor_set_vi(fastchg_ctx_t *ctx, uint32_t mv, uint32_t ma) {
    if (!ctx) { return FASTCHG_ERR_INVALID_ARG; }
    if (ctx->interlock.arena_owner == FASTCHG_ARENA_NONE) { return FASTCHG_ERR_NOT_READY; }
    return fastchg_dynamic_adjust(ctx, mv, ma, 0u, 0u);
}

void fastchg_api_vendor_stop(fastchg_ctx_t *ctx) {
    fastchg_vendor_release(ctx);
}
#endif
