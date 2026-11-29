#include <string.h>
#include "fastchg/fastchg.h"
#include "fastchg/api.h"
#include "internal/spsc_ring.h"

#if FASTCHG_ENABLE_XIAOMI
static void fastchg_uvdm_bridge(void *user_ctx, uint16_t svid, const uint32_t *vdos, uint8_t count) {
    fastchg_ctx_t *ctx = (fastchg_ctx_t *)user_ctx;
    if (ctx && svid == PD_SVID_XIAOMI && ctx->interlock.arena_owner == FASTCHG_ARENA_XIAOMI) {
        vendor_xiaomi_on_uvdm_rx(&ctx->vendor_arena.xiaomi, svid, vdos, count);
    }
}
#endif

fastchg_err_t fastchg_init(fastchg_ctx_t *ctx, const fastchg_init_t *init) {
    if (!ctx || !init) { return FASTCHG_ERR_INVALID_ARG; }
    memset(ctx, 0, sizeof(*ctx));
    ctx->time_ops = init->time_ops;
    ctx->bms = init->bms;
    ctx->pwr = init->pwr;

    fastchg_interlock_init(&ctx->interlock);
    fastchg_spsc_init(&ctx->isr_q);
    fastchg_limits_default(&ctx->limits);

#if FASTCHG_ENABLE_XIAOMI || FASTCHG_ENABLE_VOOC || FASTCHG_ENABLE_VIVO || FASTCHG_ENABLE_SCP || FASTCHG_ENABLE_UFCS
    fastchg_vendor_keys_init_placeholder(&ctx->vendor_keys);
#endif
#if FASTCHG_ENABLE_POLICY
    fastchg_policy_default_cfg(&ctx->policy_cfg);
#endif
#if FASTCHG_ENABLE_PD
    pd_pe_init(&ctx->pe, init->ucpd, init->pwr, init->bms, init->cfg,
               init->time_ops, &ctx->interlock, &ctx->limits, (pd_typec_port_mode_t)init->port_mode);
#if FASTCHG_ENABLE_XIAOMI
    ctx->pe.ext.uvdm_rx_cb = fastchg_uvdm_bridge;
    ctx->pe.ext.uvdm_user_ctx = ctx;
#endif
#endif
#if FASTCHG_ENABLE_DPDM
    {
        const fastchg_vendor_keys_t *kp = NULL;
#if FASTCHG_ENABLE_XIAOMI || FASTCHG_ENABLE_VOOC || FASTCHG_ENABLE_VIVO || FASTCHG_ENABLE_SCP || FASTCHG_ENABLE_UFCS
        kp = &ctx->vendor_keys;
#endif
        dpdm_init(&ctx->dpdm, init->dpdm_hw, init->pwr, init->mux, init->time_ops,
                  &ctx->interlock, &ctx->limits, kp);
    }
#endif
#if FASTCHG_ENABLE_SCANNER
    {
        void *pe_p = NULL, *dp_p = NULL;
        const void *va_p = NULL;
#if FASTCHG_ENABLE_PD
        pe_p = &ctx->pe;
#endif
#if FASTCHG_ENABLE_DPDM
        dp_p = &ctx->dpdm;
#endif
#if FASTCHG_ENABLE_XIAOMI || FASTCHG_ENABLE_VOOC || FASTCHG_ENABLE_VIVO || FASTCHG_ENABLE_SCP
        va_p = &ctx->vendor_arena;
#endif
        fastchg_scanner_init(&ctx->scanner, pe_p, dp_p, &ctx->interlock, va_p);
    }
#endif

    ctx->initialized = true;
    return FASTCHG_OK;
}

fastchg_err_t fastchg_set_limits(fastchg_ctx_t *ctx, const fastchg_limits_t *limits) {
    if (!ctx || !limits || limits->sink_min_mv > limits->sink_max_mv) {
        return FASTCHG_ERR_INVALID_ARG;
    }
    ctx->limits = *limits;
    return FASTCHG_OK;
}

fastchg_err_t fastchg_get_limits(const fastchg_ctx_t *ctx, fastchg_limits_t *out) {
    if (!ctx || !out) { return FASTCHG_ERR_INVALID_ARG; }
    *out = ctx->limits;
    return FASTCHG_OK;
}

#if FASTCHG_ENABLE_XIAOMI || FASTCHG_ENABLE_VOOC || FASTCHG_ENABLE_VIVO || FASTCHG_ENABLE_SCP || FASTCHG_ENABLE_UFCS
void fastchg_set_vendor_keys(fastchg_ctx_t *ctx, const fastchg_vendor_keys_t *keys) {
    if (!ctx || !keys) { return; }
    ctx->vendor_keys = *keys;
}
#endif

#if FASTCHG_ENABLE_XIAOMI || FASTCHG_ENABLE_VOOC || FASTCHG_ENABLE_VIVO || FASTCHG_ENABLE_SCP
fastchg_err_t fastchg_vendor_acquire(fastchg_ctx_t *ctx, fastchg_arena_owner_t owner) {
    bool locked_dpdm = false;
    if (!ctx || !ctx->initialized) { return FASTCHG_ERR_NOT_READY; }
    if (fastchg_interlock_has(&ctx->interlock, FASTCHG_LOCK_FAULT_OVP)) {
        return FASTCHG_ERR_INTERLOCK;
    }
    if (ctx->interlock.arena_owner != FASTCHG_ARENA_NONE && ctx->interlock.arena_owner != owner) {
        return FASTCHG_ERR_INTERLOCK;
    }
    if (owner == FASTCHG_ARENA_XIAOMI &&
        fastchg_interlock_has(&ctx->interlock, FASTCHG_LOCK_DPDM_BUS | FASTCHG_LOCK_SOURCE)) {
        return FASTCHG_ERR_INTERLOCK;
    }
#if FASTCHG_ENABLE_DPDM
    if (owner == FASTCHG_ARENA_VOOC || owner == FASTCHG_ARENA_VIVO || owner == FASTCHG_ARENA_SCP) {
        fastchg_mux_channel_t ch = (ctx->dpdm.mux && ctx->dpdm.mux->get_channel)
                                       ? ctx->dpdm.mux->get_channel(ctx->dpdm.mux->ctx) : FASTCHG_MUX_CH0_MCU;
        bool sof = (ctx->dpdm.hw && ctx->dpdm.hw->usb_sof_detected)
                       ? ctx->dpdm.hw->usb_sof_detected(ctx->dpdm.hw->ctx) : false;
        fastchg_proto_t p = (owner == FASTCHG_ARENA_VOOC) ? FASTCHG_PROTO_OPPO_SUPERVOOC :
                            (owner == FASTCHG_ARENA_VIVO) ? FASTCHG_PROTO_VIVO_FC : FASTCHG_PROTO_HUAWEI_SCP;
        fastchg_err_t err = fastchg_interlock_check_dpdm_enter(&ctx->interlock, p, ch, sof);
        if (err != FASTCHG_OK) { return err; }
        fastchg_interlock_set(&ctx->interlock, FASTCHG_LOCK_DPDM_BUS);
        ctx->interlock.dpdm_owner_proto = p;
        locked_dpdm = true;
    }
#endif
    memset(&ctx->vendor_arena, 0, sizeof(ctx->vendor_arena));
    ctx->interlock.arena_owner = owner;
#if FASTCHG_ENABLE_XIAOMI
    if (owner == FASTCHG_ARENA_XIAOMI) { vendor_xiaomi_init(&ctx->vendor_arena.xiaomi, &ctx->pe.prl, &ctx->vendor_keys); return FASTCHG_OK; }
#endif
#if FASTCHG_ENABLE_VOOC
    if (owner == FASTCHG_ARENA_VOOC) { vendor_vooc_init(&ctx->vendor_arena.vooc, ctx->dpdm.hw, &ctx->vendor_keys); return FASTCHG_OK; }
#endif
#if FASTCHG_ENABLE_VIVO
    if (owner == FASTCHG_ARENA_VIVO) { vendor_vivo_init(&ctx->vendor_arena.vivo, ctx->dpdm.hw, &ctx->vendor_keys); return FASTCHG_OK; }
#endif
#if FASTCHG_ENABLE_SCP
    if (owner == FASTCHG_ARENA_SCP) { vendor_scp_init(&ctx->vendor_arena.scp, ctx->dpdm.hw, &ctx->vendor_keys); return FASTCHG_OK; }
#endif
    if (locked_dpdm) {
        fastchg_interlock_clear(&ctx->interlock, FASTCHG_LOCK_DPDM_BUS);
        ctx->interlock.dpdm_owner_proto = FASTCHG_PROTO_NONE;
#if FASTCHG_ENABLE_DPDM
        if (ctx->dpdm.hw && ctx->dpdm.hw->set_mode) { (void)ctx->dpdm.hw->set_mode(ctx->dpdm.hw->ctx, FASTCHG_DPDM_MODE_HIZ); }
#endif
    }
    ctx->interlock.arena_owner = FASTCHG_ARENA_NONE;
    return FASTCHG_ERR_NO_SUPPORT;
}

void fastchg_vendor_release(fastchg_ctx_t *ctx) {
    if (!ctx) { return; }
    if (ctx->interlock.arena_owner == FASTCHG_ARENA_VOOC ||
        ctx->interlock.arena_owner == FASTCHG_ARENA_VIVO ||
        ctx->interlock.arena_owner == FASTCHG_ARENA_SCP) {
        fastchg_interlock_clear(&ctx->interlock, FASTCHG_LOCK_DPDM_BUS);
        ctx->interlock.dpdm_owner_proto = FASTCHG_PROTO_NONE;
#if FASTCHG_ENABLE_DPDM
        if (ctx->dpdm.hw && ctx->dpdm.hw->set_mode) { (void)ctx->dpdm.hw->set_mode(ctx->dpdm.hw->ctx, FASTCHG_DPDM_MODE_HIZ); }
#endif
    }
    {
        volatile uint8_t *vp = (volatile uint8_t *)&ctx->vendor_arena;
        size_t i;
        for (i = 0; i < sizeof(ctx->vendor_arena); ++i) { vp[i] = 0u; }
    }
    ctx->interlock.arena_owner = FASTCHG_ARENA_NONE;
}
#endif

fastchg_err_t fastchg_dynamic_adjust(fastchg_ctx_t *ctx, uint32_t target_mv, uint32_t target_ma,
                                     uint16_t step_mv, uint16_t interval_ms) {
    if (!ctx || !ctx->initialized) { return FASTCHG_ERR_NOT_READY; }
    if (fastchg_interlock_has(&ctx->interlock, FASTCHG_LOCK_FAULT_OVP)) { return FASTCHG_ERR_INTERLOCK; }
    fastchg_clamp_sink_vi(&ctx->limits, &target_mv, &target_ma);

#if FASTCHG_ENABLE_PLUGIN_API
    /* Route to registered external custom protocol plugin first if active */
    if (ctx->ext_plugin && ctx->ext_plugin_active) {
        const fastchg_plugin_t *pl = (const fastchg_plugin_t *)ctx->ext_plugin;
        if (pl->set_vi) {
            return pl->set_vi(pl->plugin_ctx, ctx, target_mv, target_ma);
        }
    }
#endif

    /* Route to active Vendor protocol if authenticated in Overlay Arena */
#if FASTCHG_ENABLE_XIAOMI
    if (ctx->interlock.arena_owner == FASTCHG_ARENA_XIAOMI && ctx->vendor_arena.xiaomi.authenticated) {
        return vendor_xiaomi_request_vi(&ctx->vendor_arena.xiaomi, target_mv, target_ma);
    }
#endif
#if FASTCHG_ENABLE_VOOC
    if (ctx->interlock.arena_owner == FASTCHG_ARENA_VOOC && ctx->vendor_arena.vooc.authenticated) {
        return vendor_vooc_set_vi(&ctx->vendor_arena.vooc, target_mv, target_ma);
    }
#endif
#if FASTCHG_ENABLE_VIVO
    if (ctx->interlock.arena_owner == FASTCHG_ARENA_VIVO && ctx->vendor_arena.vivo.authenticated) {
        return vendor_vivo_set_vi(&ctx->vendor_arena.vivo, target_mv, target_ma);
    }
#endif
#if FASTCHG_ENABLE_SCP
    if (ctx->interlock.arena_owner == FASTCHG_ARENA_SCP && ctx->vendor_arena.scp.authenticated) {
        return vendor_scp_set_vi(&ctx->vendor_arena.scp, target_mv, target_ma);
    }
#endif

    /* Route to active USB-PD contract (PPS / SPR AVS / EPR AVS / Fixed) */
#if FASTCHG_ENABLE_PD && (FASTCHG_ENABLE_PD_PPS || FASTCHG_ENABLE_PD_AVS)
    if ((ctx->pe.flags & PE_FLAG_CONTRACT) != 0u) {
        return pd_pe_dynamic_adjust(&ctx->pe, target_mv, target_ma, step_mv, interval_ms);
    }
#elif FASTCHG_ENABLE_PD
    if ((ctx->pe.flags & PE_FLAG_CONTRACT) != 0u) {
        return pd_pe_request_power(&ctx->pe, target_mv, target_ma);
    }
#endif
#if FASTCHG_ENABLE_UFCS
    if (ctx->dpdm.state == DPDM_STATE_UFCS_ACTIVE) {
        return dpdm_sink_ufcs_request(&ctx->dpdm, target_mv, target_ma);
    }
#endif
#if FASTCHG_ENABLE_QC
    if (ctx->dpdm.state == DPDM_STATE_QC_READY) {
        return dpdm_sink_qc3_set_mv(&ctx->dpdm, target_mv, (step_mv > 0u && step_mv <= 50u));
    }
#endif
    (void)step_mv; (void)interval_ms;
    return FASTCHG_ERR_NOT_READY;
}

fastchg_err_t fastchg_source_set_power_budget(fastchg_ctx_t *ctx, uint32_t max_mw, uint8_t active_slots_mask) {
    if (!ctx || !ctx->initialized) { return FASTCHG_ERR_NOT_READY; }
#if FASTCHG_ENABLE_PD && FASTCHG_ENABLE_PD_SOURCE
    return pd_pe_source_set_power_budget(&ctx->pe, max_mw, active_slots_mask);
#else
    (void)max_mw; (void)active_slots_mask;
    return FASTCHG_ERR_NO_SUPPORT;
#endif
}

fastchg_err_t fastchg_switch_mux_to_hub(fastchg_ctx_t *ctx) {
    fastchg_err_t err;
    if (!ctx || !ctx->initialized) { return FASTCHG_ERR_NOT_READY; }
    err = fastchg_interlock_check_mux_to_hub(&ctx->interlock);
    if (err != FASTCHG_OK) { return err; }
#if FASTCHG_ENABLE_DPDM
    if (ctx->dpdm.mux && ctx->dpdm.mux->set_channel) {
        err = ctx->dpdm.mux->set_channel(ctx->dpdm.mux->ctx, FASTCHG_MUX_CH1_USB_HUB);
        if (err == FASTCHG_OK) { fastchg_interlock_set(&ctx->interlock, FASTCHG_LOCK_USB_HUB); }
        return err;
    }
    return FASTCHG_ERR_NOT_READY;
#else
    return FASTCHG_ERR_NO_SUPPORT;
#endif
}

static uint32_t min_u32(uint32_t a, uint32_t b) { return (a < b) ? a : b; }

static uint32_t rem_ms(uint32_t now_ms, uint32_t start_ms, uint32_t period_ms) {
    uint32_t elapsed = now_ms - start_ms;
    return (elapsed >= period_ms) ? 0u : (period_ms - elapsed);
}

#if FASTCHG_ENABLE_TRACE
void fastchg_set_trace_cb(fastchg_ctx_t *ctx, fastchg_trace_cb_t cb, void *user_ctx) {
    if (!ctx) { return; }
    ctx->trace_cb = cb;
    ctx->trace_ctx = user_ctx;
}
#endif

bool fastchg_isr_push(fastchg_ctx_t *ctx, uint8_t ev_type, uint16_t arg0, uint8_t arg1, uint32_t now_ms) {
    fastchg_isr_event_t ev;
    if (!ctx || !ctx->initialized) { return false; }
    ev.timestamp_ms = now_ms; ev.arg0 = arg0; ev.type = ev_type; ev.arg1 = arg1;
    return fastchg_spsc_push(&ctx->isr_q, &ev);
}

static void fastchg_drain_isr_queue(fastchg_ctx_t *ctx) {
    fastchg_isr_event_t ev;
    while (fastchg_spsc_pop(&ctx->isr_q, &ev)) {
        FASTCHG_TRACE_EMIT(ctx, ev.timestamp_ms, FASTCHG_TRACE_MSG, 0u, ev.type, ev.arg0, ev.arg1, FASTCHG_OK);
        if (ev.type == FASTCHG_ISR_EV_AWD_FAULT) {
            fastchg_interlock_set(&ctx->interlock, FASTCHG_LOCK_FAULT_OVP);
            if (ctx->pwr && ctx->pwr->set_vbus_fet) { (void)ctx->pwr->set_vbus_fet(ctx->pwr->ctx, false); }
            FASTCHG_TRACE_EMIT(ctx, ev.timestamp_ms, FASTCHG_TRACE_ERR, 0u, ev.type, ev.arg0, 0u, FASTCHG_ERR_HW_FAULT);
        }
#if FASTCHG_ENABLE_PD
        else if (ev.type == FASTCHG_ISR_EV_PD_HARD_RESET) {
            pd_prl_on_phy_hard_reset(&ctx->pe.prl);
        } else if (ev.type == FASTCHG_ISR_EV_PD_TX_DONE) {
            pd_prl_on_phy_tx_done(&ctx->pe.prl, (fastchg_err_t)(int16_t)ev.arg0);
        } else if (ev.type == FASTCHG_ISR_EV_CC_CHANGE) {
            /* Wakeup signal only: pd_pe_tick() drives pd_typec_tick() so attach/detach edges are never missed */
        }
#endif
    }
}

uint32_t fastchg_next_wakeup_ms(const fastchg_ctx_t *ctx, uint32_t now_ms) {
    uint32_t next = FASTCHG_WAIT_FOREVER;
    if (!ctx || !ctx->initialized) { return FASTCHG_WAIT_FOREVER; }
    if (ctx->isr_q.head != ctx->isr_q.tail) { return 0u; }
#if FASTCHG_ENABLE_PD
    if (!ctx->pe.prl.tx_in_flight &&
        ((ctx->pe.deferred_tx_flags != 0u && ctx->pe.prl.chunk_state == PRL_CHUNK_IDLE) ||
         ctx->pe.prl.chunk_tx_pending || ctx->pe.prl.chunk_rx_req_pending)) {
        return 0u;
    }
    if (ctx->pe.typec.state == TYPEC_STATE_ATTACH_WAIT_SNK || ctx->pe.typec.state == TYPEC_STATE_ATTACH_WAIT_SRC) {
        next = min_u32(next, rem_ms(now_ms, ctx->pe.typec.state_ts_ms, PD_T_CC_DEBOUNCE_MS));
    } else if (!ctx->pe.typec.attached && ctx->pe.typec.port_mode == TYPEC_PORT_DRP &&
               (ctx->pe.typec.state == TYPEC_STATE_UNATTACHED_SNK || ctx->pe.typec.state == TYPEC_STATE_UNATTACHED_SRC)) {
        next = min_u32(next, rem_ms(now_ms, ctx->pe.typec.toggle_ts_ms, 40u));
    }
    if (ctx->pe.typec.attached || ctx->pe.state != PE_STATE_DISABLED) {
        if (ctx->pe.typec.detach_debouncing) {
            next = min_u32(next, rem_ms(now_ms, ctx->pe.typec.state_ts_ms, PD_T_PD_DEBOUNCE_MS));
        }
        if (ctx->pe.state != PE_SNK_READY && ctx->pe.state != PE_SRC_READY &&
            ctx->pe.state != PE_SRC_DISABLED && ctx->pe.state != PE_STATE_DISABLED) {
            next = min_u32(next, 10u);
        }
        if (ctx->pe.prl.tx_in_flight) {
            next = min_u32(next, ((int32_t)(ctx->pe.prl.tx_deadline_ms - now_ms) > 0) ? (ctx->pe.prl.tx_deadline_ms - now_ms) : 0u);
        }
        if (ctx->pe.prl.chunk_state != PRL_CHUNK_IDLE) {
            next = min_u32(next, ((int32_t)(ctx->pe.prl.chunk_deadline_ms - now_ms) > 0) ? (ctx->pe.prl.chunk_deadline_ms - now_ms) : 0u);
        }
#if FASTCHG_ENABLE_PD_BIST
        if (ctx->pe.bist_active) {
            next = min_u32(next, rem_ms(now_ms, ctx->pe.bist_ts_ms, 45u));
        }
#endif
#if FASTCHG_ENABLE_PD_EXT_MSGS
        if ((ctx->pe.flags & PE_FLAG_AUTO_INTERR) != 0u && !ctx->pe.prl.tx_in_flight) {
            next = min_u32(next, 10u);
        }
#endif
#if FASTCHG_ENABLE_PD_SOURCE
        if (ctx->pe.state == PE_SRC_BLEED_SAFE0V) {
            next = min_u32(next, rem_ms(now_ms, ctx->pe.bleed_start_ms, PD_T_SAFE0V_MS));
        } else if (ctx->pe.state == PE_SRC_RAMP_VBUS || ctx->pe.state == PE_SRC_PREBUILD_5V) {
            next = min_u32(next, 5u);
        }
#endif
#if FASTCHG_ENABLE_PD_PPS || FASTCHG_ENABLE_PD_AVS
        if (ctx->pe.dyn_ramp.active && ctx->pe.state == PE_SNK_READY && !ctx->pe.prl.tx_in_flight) {
            next = min_u32(next, rem_ms(now_ms, ctx->pe.dyn_ramp.last_step_ms, ctx->pe.dyn_ramp.interval_ms));
        }
        if ((ctx->pe.flags & PE_FLAG_PPS) != 0u) {
            if (ctx->pe.prl.prole == FASTCHG_ROLE_SOURCE && ctx->pe.state == PE_SRC_READY) {
                next = min_u32(next, rem_ms(now_ms, ctx->pe.pps_hb_ts_ms, PD_T_PPS_TIMEOUT_MS));
            } else if (ctx->pe.prl.prole == FASTCHG_ROLE_SINK && ctx->pe.state == PE_SNK_READY && !ctx->pe.prl.tx_in_flight) {
                next = min_u32(next, rem_ms(now_ms, ctx->pe.pps_hb_ts_ms, PD_T_PPS_REQUEST_MS));
            }
        }
#endif
#if FASTCHG_ENABLE_PD_EPR
        if ((ctx->pe.flags & PE_FLAG_EPR) != 0u) {
            if (ctx->pe.prl.prole == FASTCHG_ROLE_SOURCE && ctx->pe.state == PE_SRC_READY) {
                next = min_u32(next, rem_ms(now_ms, ctx->pe.epr_hb_ts_ms, PD_T_EPR_SRC_TIMEOUT_MS));
            } else if (ctx->pe.prl.prole == FASTCHG_ROLE_SINK && ctx->pe.state == PE_SNK_READY &&
                       !ctx->pe.prl.tx_in_flight && ctx->pe.prl.chunk_state == PRL_CHUNK_IDLE) {
                next = min_u32(next, rem_ms(now_ms, ctx->pe.epr_hb_ts_ms, PD_T_EPR_KEEPALIVE_MS));
            }
        }
#endif
    }
#endif
#if FASTCHG_ENABLE_DPDM
    if (ctx->dpdm.state != DPDM_STATE_IDLE) {
#if FASTCHG_ENABLE_UFCS
        if (ctx->dpdm.state == DPDM_STATE_UFCS_ACTIVE) {
            uint32_t ufcs_p = (ctx->dpdm.ov.ufcs.wdt_ms >= 200u) ? (uint32_t)(ctx->dpdm.ov.ufcs.wdt_ms / 2u) : 500u;
            next = min_u32(next, rem_ms(now_ms, ctx->dpdm.ov.ufcs.wdt_ts_ms, ufcs_p));
        } else if (ctx->dpdm.state == DPDM_STATE_SRC_UFCS_ACTIVE) {
            next = min_u32(next, rem_ms(now_ms, ctx->dpdm.ov.ufcs.wdt_ts_ms, ctx->dpdm.ov.ufcs.wdt_ms));
        } else
#endif
        if (ctx->dpdm.state != DPDM_STATE_QC_READY) {
            next = min_u32(next, 5u);
        }
#if FASTCHG_ENABLE_QC
        else if (ctx->dpdm.ov.qc.pulses_pending != 0) {
            next = min_u32(next, 2u);
        }
#endif
    }
#endif
#if FASTCHG_ENABLE_XIAOMI || FASTCHG_ENABLE_VOOC || FASTCHG_ENABLE_VIVO || FASTCHG_ENABLE_SCP
    if (ctx->interlock.arena_owner != FASTCHG_ARENA_NONE) {
        next = min_u32(next, 100u);
    }
#endif
#if FASTCHG_ENABLE_PLUGIN_API
    if (ctx->ext_plugin && ctx->ext_plugin_active) { next = min_u32(next, 10u); }
#endif
    (void)now_ms; (void)min_u32; (void)rem_ms;
    return next;
}

void fastchg_poll(fastchg_ctx_t *ctx, uint32_t now_ms) {
#if FASTCHG_ENABLE_PD
    bool was_attached;
#endif
    if (!ctx || !ctx->initialized) { return; }
    fastchg_drain_isr_queue(ctx);
#if FASTCHG_ENABLE_PD
    was_attached = ctx->pe.typec.attached;
    pd_pe_tick(&ctx->pe, now_ms);
    if (was_attached && !ctx->pe.typec.attached) {
#if FASTCHG_ENABLE_DPDM
        dpdm_reset(&ctx->dpdm);
#endif
#if FASTCHG_ENABLE_XIAOMI || FASTCHG_ENABLE_VOOC || FASTCHG_ENABLE_VIVO || FASTCHG_ENABLE_SCP
        fastchg_vendor_release(ctx);
#endif
#if FASTCHG_ENABLE_PLUGIN_API
        if (ctx->ext_plugin && ctx->ext_plugin_active) {
            const fastchg_plugin_t *pl = (const fastchg_plugin_t *)ctx->ext_plugin;
            if (pl->stop) { pl->stop(pl->plugin_ctx, ctx); }
            ctx->ext_plugin_active = false;
        }
#endif
    }
#endif
#if FASTCHG_ENABLE_DPDM
    dpdm_tick(&ctx->dpdm, now_ms);
#endif
#if FASTCHG_ENABLE_XIAOMI || FASTCHG_ENABLE_VOOC || FASTCHG_ENABLE_VIVO || FASTCHG_ENABLE_SCP
    if (ctx->interlock.arena_owner != FASTCHG_ARENA_NONE &&
        fastchg_interlock_has(&ctx->interlock, FASTCHG_LOCK_FAULT_OVP)) {
        fastchg_vendor_release(ctx);
    }
#endif
#if FASTCHG_ENABLE_PLUGIN_API
    if (ctx->ext_plugin && ctx->ext_plugin_active &&
        fastchg_interlock_has(&ctx->interlock, FASTCHG_LOCK_FAULT_OVP)) {
        const fastchg_plugin_t *pl = (const fastchg_plugin_t *)ctx->ext_plugin;
        if (pl->stop) { pl->stop(pl->plugin_ctx, ctx); }
        ctx->ext_plugin_active = false;
    }
#endif
#if FASTCHG_ENABLE_XIAOMI
    if (ctx->interlock.arena_owner == FASTCHG_ARENA_XIAOMI) {
        vendor_xiaomi_tick(&ctx->vendor_arena.xiaomi, now_ms);
        if (ctx->vendor_arena.xiaomi.state == XIAOMI_STATE_ERROR) { fastchg_vendor_release(ctx); }
    }
#endif
#if FASTCHG_ENABLE_VOOC
    if (ctx->interlock.arena_owner == FASTCHG_ARENA_VOOC) {
        if (fastchg_interlock_has(&ctx->interlock, FASTCHG_LOCK_USB_HUB | FASTCHG_LOCK_PD_ACTIVE)) { fastchg_vendor_release(ctx); }
        else {
            vendor_vooc_tick(&ctx->vendor_arena.vooc, now_ms);
            if (ctx->vendor_arena.vooc.state == VOOC_STATE_ERROR) { fastchg_vendor_release(ctx); }
        }
    }
#endif
#if FASTCHG_ENABLE_VIVO
    if (ctx->interlock.arena_owner == FASTCHG_ARENA_VIVO) {
        if (fastchg_interlock_has(&ctx->interlock, FASTCHG_LOCK_USB_HUB | FASTCHG_LOCK_PD_ACTIVE)) { fastchg_vendor_release(ctx); }
        else {
            vendor_vivo_tick(&ctx->vendor_arena.vivo, now_ms);
            if (ctx->vendor_arena.vivo.state == VIVO_STATE_ERROR) { fastchg_vendor_release(ctx); }
        }
    }
#endif
#if FASTCHG_ENABLE_SCP
    if (ctx->interlock.arena_owner == FASTCHG_ARENA_SCP) {
        if (fastchg_interlock_has(&ctx->interlock, FASTCHG_LOCK_USB_HUB | FASTCHG_LOCK_PD_ACTIVE)) { fastchg_vendor_release(ctx); }
        else {
            vendor_scp_tick(&ctx->vendor_arena.scp, now_ms);
            if (ctx->vendor_arena.scp.state == SCP_STATE_ERROR) { fastchg_vendor_release(ctx); }
        }
    }
#endif
#if FASTCHG_ENABLE_PLUGIN_API
    if (ctx->ext_plugin && ctx->ext_plugin_active) {
        const fastchg_plugin_t *pl = (const fastchg_plugin_t *)ctx->ext_plugin;
        if (pl->tick) { pl->tick(pl->plugin_ctx, ctx, now_ms); }
    }
#endif
}

void fastchg_tick(fastchg_ctx_t *ctx) {
    uint32_t now_ms;
    if (!ctx || !ctx->initialized) { return; }
    now_ms = (ctx->time_ops && ctx->time_ops->now_ms) ? ctx->time_ops->now_ms(ctx->time_ops->ctx) : 0u;
    fastchg_poll(ctx, now_ms);
}

#if FASTCHG_ENABLE_SCANNER
fastchg_err_t fastchg_scan_charger(fastchg_ctx_t *ctx, fastchg_charger_report_t *out) {
    uint32_t now_ms;
    if (!ctx || !ctx->initialized) { return FASTCHG_ERR_NOT_READY; }
    now_ms = (ctx->time_ops && ctx->time_ops->now_ms) ? ctx->time_ops->now_ms(ctx->time_ops->ctx) : 0u;
    return fastchg_scanner_run(&ctx->scanner, now_ms, out);
}
#endif

#if FASTCHG_ENABLE_POLICY
fastchg_err_t fastchg_run_policy(fastchg_ctx_t *ctx, fastchg_policy_decision_t *out) {
    uint32_t vbus_mv = 5000u; int32_t ibus_ma = 0; int16_t temp_deci_c = 250;
    fastchg_charger_report_t rep;
    fastchg_err_t err;
    void *pe_p = NULL, *dp_p = NULL;
    if (!ctx || !ctx->initialized) { return FASTCHG_ERR_NOT_READY; }
    if (ctx->pwr && ctx->pwr->read_telemetry) { (void)ctx->pwr->read_telemetry(ctx->pwr->ctx, &vbus_mv, &ibus_ma, &temp_deci_c); }
    memset(&rep, 0, sizeof(rep));
#if FASTCHG_ENABLE_SCANNER
    (void)fastchg_scan_charger(ctx, &rep);
#endif
    err = fastchg_policy_compute(&ctx->policy_cfg, ctx->bms, &rep, temp_deci_c, &ctx->last_decision);
    if (err != FASTCHG_OK) { return err; }
    if (out) { *out = ctx->last_decision; }
#if FASTCHG_ENABLE_PD
    pe_p = &ctx->pe;
#endif
#if FASTCHG_ENABLE_DPDM
    dp_p = &ctx->dpdm;
#endif
    if (ctx->last_decision.chosen_proto == FASTCHG_PROTO_XIAOMI_VDM ||
        ctx->last_decision.chosen_proto == FASTCHG_PROTO_OPPO_VOOC ||
        ctx->last_decision.chosen_proto == FASTCHG_PROTO_OPPO_SUPERVOOC ||
        ctx->last_decision.chosen_proto == FASTCHG_PROTO_VIVO_FC ||
        ctx->last_decision.chosen_proto == FASTCHG_PROTO_HUAWEI_SCP) {
        return fastchg_dynamic_adjust(ctx, ctx->last_decision.desired_vbus_mv,
                                      ctx->last_decision.desired_ibus_ma, 0u, 0u);
    }
    return fastchg_policy_apply(&ctx->last_decision, pe_p, dp_p);
}
#endif
