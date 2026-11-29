#include <string.h>
#include "fastchg/config.h"
#if FASTCHG_ENABLE_DPDM
#include "fastchg/dpdm.h"
#include "fastchg/crc.h"
#include "fastchg/vendor.h"

#define BC12_PRI_WAIT_MS    40u
#define BC12_SEC_WAIT_MS    40u
#define QC_HOLD_WAIT_MS     1250u
#define QC_PULSE_GAP_MS     2u
#define AFC_FCP_UI_US       160u

static uint32_t dpdm_now(const dpdm_engine_t *eng) {
    return (eng->time_ops && eng->time_ops->now_ms) ? eng->time_ops->now_ms(eng->time_ops->ctx) : 0u;
}

static fastchg_err_t dpdm_check_and_lock(dpdm_engine_t *eng, fastchg_proto_t proto) {
    fastchg_mux_channel_t ch = FASTCHG_MUX_CH0_MCU;
    bool sof = false;
    if (eng->mux && eng->mux->get_channel) { ch = eng->mux->get_channel(eng->mux->ctx); }
    if (eng->hw && eng->hw->usb_sof_detected) { sof = eng->hw->usb_sof_detected(eng->hw->ctx); }
    if (eng->interlock) {
        fastchg_err_t err = fastchg_interlock_check_dpdm_enter(eng->interlock, proto, ch, sof);
        if (err != FASTCHG_OK) { return err; }
        fastchg_interlock_set(eng->interlock, FASTCHG_LOCK_DPDM_BUS);
        eng->interlock->dpdm_owner_proto = proto;
    }
    return FASTCHG_OK;
}

#if FASTCHG_ENABLE_UFCS
uint16_t dpdm_ufcs_encode_frame(uint8_t *out, uint16_t max_len, uint8_t dev_addr,
                                uint8_t msg_num, uint8_t ver, uint8_t mtype,
                                uint8_t cmd, const uint8_t *payload, uint8_t plen) {
    uint16_t hdr, total = (uint16_t)(6u + plen);
    if (!out || max_len < total || (plen > 0u && !payload)) { return 0u; }
    hdr = (uint16_t)(((uint16_t)(dev_addr & 7u) << 13) | ((uint16_t)(msg_num & 0x0Fu) << 9) |
                     ((uint16_t)(ver & 0x3Fu) << 3) | ((uint16_t)(mtype & 7u)));
    out[0] = UFCS_SYNC_BYTE; out[1] = (uint8_t)(hdr >> 8); out[2] = (uint8_t)(hdr & 0xFFu);
    out[3] = cmd; out[4] = plen;
    if (plen > 0u) { memcpy(&out[5], payload, plen); }
    out[5u + plen] = fastchg_crc8_ufcs(&out[1], (size_t)(4u + plen));
    return total;
}

fastchg_err_t dpdm_ufcs_decode_frame(const uint8_t *in, uint16_t len, uint8_t *dev_addr,
                                     uint8_t *msg_num, uint8_t *ver, uint8_t *mtype,
                                     uint8_t *cmd, const uint8_t **payload, uint8_t *plen) {
    uint16_t hdr;
    uint8_t pl, calc_crc;
    if (!in || len < 6u || in[0] != UFCS_SYNC_BYTE) { return FASTCHG_ERR_PROTOCOL; }
    pl = in[4];
    if (len < (uint16_t)(6u + pl)) { return FASTCHG_ERR_PROTOCOL; }
    calc_crc = fastchg_crc8_ufcs(&in[1], (size_t)(4u + pl));
    if (calc_crc != in[5u + pl]) { return FASTCHG_ERR_CRC; }
    hdr = (uint16_t)(((uint16_t)in[1] << 8) | in[2]);
    if (dev_addr) { *dev_addr = (uint8_t)((hdr >> 13) & 7u); }
    if (msg_num)  { *msg_num  = (uint8_t)((hdr >> 9) & 0x0Fu); }
    if (ver)      { *ver      = (uint8_t)((hdr >> 3) & 0x3Fu); }
    if (mtype)    { *mtype    = (uint8_t)(hdr & 7u); }
    if (cmd)      { *cmd      = in[3]; }
    if (payload)  { *payload  = &in[5]; }
    if (plen)     { *plen     = pl; }
    return FASTCHG_OK;
}
#endif

void dpdm_init(dpdm_engine_t *eng,
               const fastchg_dpdm_hal_t *hw,
               const fastchg_power_ops_t *pwr,
               const fastchg_mux_ops_t *mux,
               const fastchg_time_ops_t *time_ops,
               fastchg_interlock_t *interlock,
               const fastchg_limits_t *limits,
               const fastchg_vendor_keys_t *keys) {
    if (!eng) { return; }
    memset(eng, 0, sizeof(*eng));
    eng->hw = hw; eng->pwr = pwr; eng->mux = mux; eng->time_ops = time_ops;
    eng->interlock = interlock; eng->limits = limits; eng->keys = keys;
    eng->current_mv = 5000u; eng->current_ma = 500u;
}

void dpdm_reset(dpdm_engine_t *eng) {
    if (!eng) { return; }
    eng->state = DPDM_STATE_IDLE;
    eng->active_proto = FASTCHG_PROTO_NONE;
    eng->current_mv = 5000u; eng->current_ma = 500u;
    memset(&eng->ov, 0, sizeof(eng->ov));
    if (eng->interlock) {
        fastchg_interlock_clear(eng->interlock, FASTCHG_LOCK_DPDM_BUS);
        eng->interlock->dpdm_owner_proto = FASTCHG_PROTO_NONE;
    }
    if (eng->hw && eng->hw->set_mode) { (void)eng->hw->set_mode(eng->hw->ctx, FASTCHG_DPDM_MODE_HIZ); }
}

#if FASTCHG_ENABLE_BC12_LEGACY
fastchg_err_t dpdm_sink_start_bc12(dpdm_engine_t *eng) {
    uint32_t dp_mv = 0u, dm_mv = 0u;
    if (!eng || !eng->hw) { return FASTCHG_ERR_INVALID_ARG; }
    eng->role = FASTCHG_ROLE_SINK;
    if (eng->mux && eng->mux->set_channel) { (void)eng->mux->set_channel(eng->mux->ctx, FASTCHG_MUX_CH0_MCU); }
    if (eng->interlock) { fastchg_interlock_clear(eng->interlock, FASTCHG_LOCK_USB_HUB); }
    if (eng->hw->set_mode) { (void)eng->hw->set_mode(eng->hw->ctx, FASTCHG_DPDM_MODE_DAC_ADC); }
    if (eng->hw->set_dp_mv) { (void)eng->hw->set_dp_mv(eng->hw->ctx, -1); }
    if (eng->hw->set_dm_mv) { (void)eng->hw->set_dm_mv(eng->hw->ctx, -1); }
    if (eng->hw->read_dpdm_mv) {
        (void)eng->hw->read_dpdm_mv(eng->hw->ctx, &dp_mv, &dm_mv);
        if (dp_mv >= 2500u && dp_mv <= 2900u && dm_mv >= 2500u && dm_mv <= 2900u) {
            eng->active_proto = FASTCHG_PROTO_APPLE_2P4A;
            eng->current_mv = 5000u; eng->current_ma = 2400u; eng->state = DPDM_STATE_IDLE;
            return FASTCHG_OK;
        }
        if (dp_mv >= 1050u && dp_mv <= 1350u && dm_mv >= 1050u && dm_mv <= 1350u) {
            eng->active_proto = FASTCHG_PROTO_SAMSUNG_2A;
            eng->current_mv = 5000u; eng->current_ma = 2000u; eng->state = DPDM_STATE_IDLE;
            return FASTCHG_OK;
        }
    }
    if (eng->hw->set_dp_mv) { (void)eng->hw->set_dp_mv(eng->hw->ctx, 600); }
    eng->state = DPDM_STATE_BC12_PRI_WAIT;
    eng->state_ts_ms = dpdm_now(eng);
    return FASTCHG_OK;
}
#endif

#if FASTCHG_ENABLE_QC
fastchg_err_t dpdm_sink_start_qc(dpdm_engine_t *eng) {
    fastchg_err_t err;
    if (!eng || !eng->hw) { return FASTCHG_ERR_INVALID_ARG; }
    err = dpdm_check_and_lock(eng, FASTCHG_PROTO_QC2_0);
    if (err != FASTCHG_OK) { return err; }
    memset(&eng->ov, 0, sizeof(eng->ov));
    eng->role = FASTCHG_ROLE_SINK;
    if (eng->mux && eng->mux->set_channel) { (void)eng->mux->set_channel(eng->mux->ctx, FASTCHG_MUX_CH0_MCU); }
    if (eng->hw->set_mode) { (void)eng->hw->set_mode(eng->hw->ctx, FASTCHG_DPDM_MODE_DAC_ADC); }
    if (eng->hw->set_dp_mv) { (void)eng->hw->set_dp_mv(eng->hw->ctx, 600); }
    if (eng->hw->set_dm_mv) { (void)eng->hw->set_dm_mv(eng->hw->ctx, -1); }
    eng->state = DPDM_STATE_QC_HOLD_WAIT;
    eng->state_ts_ms = dpdm_now(eng);
    return FASTCHG_OK;
}

fastchg_err_t dpdm_sink_qc2_set_mv(dpdm_engine_t *eng, uint32_t mv) {
#if !FASTCHG_ENABLE_QC2
    (void)eng; (void)mv; return FASTCHG_ERR_NO_SUPPORT;
#else
    int32_t dp = 600, dm = 0;
    if (!eng || !eng->hw) { return FASTCHG_ERR_INVALID_ARG; }
    if (eng->state != DPDM_STATE_QC_READY) { return FASTCHG_ERR_NOT_READY; }
    if (eng->limits && mv > eng->limits->sink_max_mv) {
        mv = (eng->limits->sink_max_mv >= 12000u) ? 12000u :
             (eng->limits->sink_max_mv >= 9000u)  ? 9000u  : 5000u;
    }
    if (mv == 9000u) { dp = 3300; dm = 600; }
    else if (mv == 12000u) { dp = 600; dm = 600; }
    else if (mv == 20000u) { dp = 3300; dm = 3300; }
    else if (mv == 5000u) { dp = 600; dm = 0; }
    else { return FASTCHG_ERR_INVALID_ARG; }
    if (eng->hw->set_dp_mv) { (void)eng->hw->set_dp_mv(eng->hw->ctx, dp); }
    if (eng->hw->set_dm_mv) { (void)eng->hw->set_dm_mv(eng->hw->ctx, dm); }
    eng->ov.qc.continuous = false;
    eng->active_proto = FASTCHG_PROTO_QC2_0;
    eng->current_mv = (uint16_t)mv; eng->target_mv = (uint16_t)mv;
    return FASTCHG_OK;
#endif
}

fastchg_err_t dpdm_sink_qc3_set_mv(dpdm_engine_t *eng, uint32_t mv, bool is_qc3_plus) {
#if !FASTCHG_ENABLE_QC3
    (void)eng; (void)mv; (void)is_qc3_plus; return FASTCHG_ERR_NO_SUPPORT;
#else
    uint32_t step, ma_dummy = 3000u;
    int32_t diff;
    if (!eng || !eng->hw) { return FASTCHG_ERR_INVALID_ARG; }
    if (eng->state != DPDM_STATE_QC_READY) { return FASTCHG_ERR_NOT_READY; }
    if (eng->limits) { fastchg_clamp_sink_vi(eng->limits, &mv, &ma_dummy); }
    if (mv < 3300u || mv > 20000u) { return FASTCHG_ERR_INVALID_ARG; }
    if (!eng->ov.qc.continuous) {
        if (eng->hw->set_dp_mv) { (void)eng->hw->set_dp_mv(eng->hw->ctx, 600); }
        if (eng->hw->set_dm_mv) { (void)eng->hw->set_dm_mv(eng->hw->ctx, 3300); }
        eng->ov.qc.continuous = true;
    }
    eng->ov.qc.is_qc3_plus = is_qc3_plus;
    eng->active_proto = is_qc3_plus ? FASTCHG_PROTO_QC3_PLUS : FASTCHG_PROTO_QC3_0;
    step = is_qc3_plus ? 20u : 200u;
    diff = (int32_t)mv - (int32_t)eng->current_mv;
    eng->ov.qc.pulses_pending = (int16_t)(diff / (int32_t)step);
    eng->target_mv = (uint16_t)mv;
    eng->ov.qc.last_pulse_ms = dpdm_now(eng);
    return FASTCHG_OK;
#endif
}

fastchg_err_t dpdm_source_on_qc_pulse(dpdm_engine_t *eng, bool inc, bool is_qc3_plus) {
#if !(FASTCHG_ENABLE_QC3 && FASTCHG_ENABLE_DPDM_SOURCE)
    (void)eng; (void)inc; (void)is_qc3_plus; return FASTCHG_ERR_NO_SUPPORT;
#else
    uint16_t step = is_qc3_plus ? 20u : 200u;
    uint32_t next_mv;
    uint32_t max_mv = (eng && eng->limits && eng->limits->source_max_mv > 0u) ? eng->limits->source_max_mv : 20000u;
    if (!eng) { return FASTCHG_ERR_INVALID_ARG; }
    if (eng->interlock && fastchg_interlock_has(eng->interlock, FASTCHG_LOCK_PD_ACTIVE)) { return FASTCHG_ERR_INTERLOCK; }
    if (eng->state != DPDM_STATE_SRC_LEGACY_ADV && eng->state != DPDM_STATE_SRC_QC_READY && eng->state != DPDM_STATE_SRC_BC12_DCP) { return FASTCHG_ERR_NOT_READY; }
    next_mv = inc ? ((uint32_t)eng->current_mv + step) : ((eng->current_mv > step) ? ((uint32_t)eng->current_mv - step) : 3600u);
    if (next_mv > max_mv) { next_mv = max_mv; }
    if (next_mv < 3600u) { next_mv = 3600u; }
    eng->current_mv = (uint16_t)next_mv;
    eng->active_proto = is_qc3_plus ? FASTCHG_PROTO_QC3_PLUS : FASTCHG_PROTO_QC3_0;
    if (eng->pwr && eng->pwr->set_vbus_target) {
        uint16_t slew = (eng->limits && eng->limits->slew_mv_per_ms > 0u) ? eng->limits->slew_mv_per_ms : 15u;
        return eng->pwr->set_vbus_target(eng->pwr->ctx, next_mv, 3000u, slew);
    }
    return FASTCHG_OK;
#endif
}
#endif

#if FASTCHG_ENABLE_UFCS
static fastchg_err_t ufcs_tx_rx(dpdm_engine_t *eng, uint8_t mtype, uint8_t cmd,
                                const uint8_t *pl, uint8_t plen,
                                uint8_t *rx_buf, uint16_t rx_max, uint16_t *rx_len) {
    uint8_t tx[64];
    uint16_t tx_len;
    fastchg_err_t err;
    uint8_t ver = (eng->ov.ufcs.ver == UFCS_VER_2_0) ? UFCS_VER_2_0 : UFCS_VER_1_0;
    uint8_t addr = (eng->role == FASTCHG_ROLE_SOURCE) ? UFCS_ADDR_SINK : UFCS_ADDR_SOURCE;

    tx_len = dpdm_ufcs_encode_frame(tx, (uint16_t)sizeof(tx), addr, eng->ov.ufcs.msg_num,
                                    ver, mtype, cmd, pl, plen);
    if (tx_len == 0u) { return FASTCHG_ERR_OVERFLOW; }
    eng->ov.ufcs.msg_num = (uint8_t)((eng->ov.ufcs.msg_num + 1u) & 0x0Fu);
    if (!eng->hw || !eng->hw->uart_tx || !eng->hw->uart_rx) { return FASTCHG_ERR_NOT_READY; }
    err = eng->hw->uart_tx(eng->hw->ctx, tx, tx_len);
    if (err != FASTCHG_OK) { return err; }
    return eng->hw->uart_rx(eng->hw->ctx, rx_buf, rx_max, rx_len);
}

fastchg_err_t dpdm_sink_ufcs_handshake(dpdm_engine_t *eng) {
    uint8_t rx[80]; uint16_t rlen = 0u;
    uint8_t addr, mnum, ver, mtype, cmd, plen;
    const uint8_t *pl;
    fastchg_err_t err;

    if (!eng || !eng->hw) { return FASTCHG_ERR_INVALID_ARG; }
    err = dpdm_check_and_lock(eng, FASTCHG_PROTO_UFCS_2_0);
    if (err != FASTCHG_OK) { return err; }

    memset(&eng->ov, 0, sizeof(eng->ov));
    eng->ov.ufcs.wdt_ms = 5000u; eng->ov.ufcs.ver = UFCS_VER_2_0; eng->role = FASTCHG_ROLE_SINK;
    if (eng->mux && eng->mux->set_channel) { (void)eng->mux->set_channel(eng->mux->ctx, FASTCHG_MUX_CH0_MCU); }
    if (eng->hw->set_mode) { (void)eng->hw->set_mode(eng->hw->ctx, FASTCHG_DPDM_MODE_UFCS_UART); }
    if (eng->hw->set_comp_thresh_mv) { (void)eng->hw->set_comp_thresh_mv(eng->hw->ctx, 1200u); }

    err = ufcs_tx_rx(eng, UFCS_MTYPE_CTRL, UFCS_CTRL_PING, NULL, 0u, rx, (uint16_t)sizeof(rx), &rlen);
    if (err != FASTCHG_OK) { dpdm_reset(eng); return err; }
    err = dpdm_ufcs_decode_frame(rx, rlen, &addr, &mnum, &ver, &mtype, &cmd, &pl, &plen);
    if (err != FASTCHG_OK || cmd != UFCS_CTRL_ACK) { dpdm_reset(eng); return (err != FASTCHG_OK) ? err : FASTCHG_ERR_REJECTED; }
    eng->ov.ufcs.ver = (ver >= UFCS_VER_2_0) ? UFCS_VER_2_0 : UFCS_VER_1_0;
    eng->active_proto = (eng->ov.ufcs.ver >= UFCS_VER_2_0) ? FASTCHG_PROTO_UFCS_2_0 : FASTCHG_PROTO_UFCS_1_0;

    err = ufcs_tx_rx(eng, UFCS_MTYPE_CTRL, UFCS_CTRL_GET_OUT_CAP, NULL, 0u, rx, (uint16_t)sizeof(rx), &rlen);
    if (err == FASTCHG_OK &&
        dpdm_ufcs_decode_frame(rx, rlen, &addr, &mnum, &ver, &mtype, &cmd, &pl, &plen) == FASTCHG_OK &&
        mtype == UFCS_MTYPE_DATA && cmd == UFCS_DATA_OUT_CAP) {
        uint8_t n = (uint8_t)(plen / 8u), i;
        if (n > FASTCHG_MAX_UFCS_CAPS) { n = FASTCHG_MAX_UFCS_CAPS; }
        eng->ov.ufcs.cap_count = n;
        for (i = 0; i < n; ++i) {
            const uint8_t *c = &pl[(uint16_t)i * 8u];
            eng->ov.ufcs.caps[i].mode_idx = (uint8_t)(i + 1u);
            eng->ov.ufcs.caps[i].min_mv = (uint16_t)((((uint16_t)c[0] << 8) | c[1]) * 10u);
            eng->ov.ufcs.caps[i].max_mv = (uint16_t)((((uint16_t)c[2] << 8) | c[3]) * 10u);
            eng->ov.ufcs.caps[i].min_ma = (uint16_t)((uint16_t)c[4] * 10u);
            eng->ov.ufcs.caps[i].max_ma = (uint16_t)((((uint16_t)c[5] << 8) | c[6]) * 10u);
            eng->ov.ufcs.caps[i].step_mv = 10u; eng->ov.ufcs.caps[i].step_ma = 10u;
        }
    }
    {
        uint8_t wdt_pl[2] = { (uint8_t)(eng->ov.ufcs.wdt_ms >> 8), (uint8_t)(eng->ov.ufcs.wdt_ms & 0xFFu) };
        (void)ufcs_tx_rx(eng, UFCS_MTYPE_DATA, UFCS_DATA_CFG_WDT, wdt_pl, 2u, rx, (uint16_t)sizeof(rx), &rlen);
    }
    eng->state = DPDM_STATE_UFCS_ACTIVE;
    eng->ov.ufcs.wdt_ts_ms = dpdm_now(eng);
    return FASTCHG_OK;
}

fastchg_err_t dpdm_sink_ufcs_authenticate(dpdm_engine_t *eng) {
#if !FASTCHG_ENABLE_UFCS_AUTH
    (void)eng; return FASTCHG_ERR_NO_SUPPORT;
#else
    uint8_t req[8] = { 0x01u, 0x11u, 0x22u, 0x33u, 0x44u, 0x55u, 0x66u, 0x77u };
    uint8_t rx[64], exp[8];
    uint16_t rlen = 0u;
    uint8_t addr, mnum, ver, mtype, cmd, plen;
    const uint8_t *pl;
    fastchg_err_t err;

    if (!eng || eng->state != DPDM_STATE_UFCS_ACTIVE) { return FASTCHG_ERR_NOT_READY; }
    if (!eng->keys || !eng->keys->ufcs_key_loaded) { return FASTCHG_ERR_KEY_NOT_SET; }

    err = ufcs_tx_rx(eng, UFCS_MTYPE_DATA, UFCS_DATA_VERIFY_REQ, req, 8u, rx, (uint16_t)sizeof(rx), &rlen);
    if (err != FASTCHG_OK) { return err; }
    err = dpdm_ufcs_decode_frame(rx, rlen, &addr, &mnum, &ver, &mtype, &cmd, &pl, &plen);
    if (err != FASTCHG_OK || cmd != UFCS_DATA_VERIFY_RESP || plen < 8u) { return FASTCHG_ERR_AUTH_FAIL; }

    err = eng->keys->ufcs_sign_cb
              ? eng->keys->ufcs_sign_cb(eng->keys->ufcs_key, req, 8u, exp, 8u, eng->keys->crypto_user_ctx)
              : fastchg_vendor_default_mac(eng->keys->ufcs_key, req, 8u, exp, 8u);
    if (err != FASTCHG_OK || memcmp(exp, pl, 8u) != 0) { return FASTCHG_ERR_AUTH_FAIL; }
    eng->ov.ufcs.authenticated = true;
    return FASTCHG_OK;
#endif
}

fastchg_err_t dpdm_sink_ufcs_request(dpdm_engine_t *eng, uint32_t mv, uint32_t ma) {
    uint8_t req[8], rx[64]; uint16_t rlen = 0u;
    uint8_t addr, mnum, ver, mtype, cmd, plen, idx = 1u, i;
    const uint8_t *pl;
    fastchg_err_t err;

    if (!eng || eng->state != DPDM_STATE_UFCS_ACTIVE) { return FASTCHG_ERR_NOT_READY; }
    /* Validate before clamping: fastchg_clamp_sink_vi() raises 0V to sink_min_mv,
       which would otherwise make the zero-voltage guard unreachable. */
    if (mv == 0u) { return FASTCHG_ERR_INVALID_ARG; }
    if (eng->limits) { fastchg_clamp_sink_vi(eng->limits, &mv, &ma); }
    /* UFCS 2.0 40W auth-free ceiling unless authenticated */
    if (!eng->ov.ufcs.authenticated && eng->ov.ufcs.ver >= UFCS_VER_2_0 && ((uint64_t)mv * ma) / 1000u > 40000u) {
        ma = 40000000u / mv;
    }
    for (i = 0; i < eng->ov.ufcs.cap_count; ++i) {
        if (mv >= eng->ov.ufcs.caps[i].min_mv && mv <= eng->ov.ufcs.caps[i].max_mv) {
            idx = eng->ov.ufcs.caps[i].mode_idx;
            if (ma > eng->ov.ufcs.caps[i].max_ma) { ma = eng->ov.ufcs.caps[i].max_ma; }
            break;
        }
    }
    memset(req, 0, sizeof(req));
    req[0] = idx;
    req[1] = (uint8_t)((mv / 10u) >> 8); req[2] = (uint8_t)((mv / 10u) & 0xFFu);
    req[3] = (uint8_t)((ma / 10u) >> 8); req[4] = (uint8_t)((ma / 10u) & 0xFFu);

    err = ufcs_tx_rx(eng, UFCS_MTYPE_DATA, UFCS_DATA_REQUEST, req, 8u, rx, (uint16_t)sizeof(rx), &rlen);
    if (err != FASTCHG_OK) { return err; }
    err = dpdm_ufcs_decode_frame(rx, rlen, &addr, &mnum, &ver, &mtype, &cmd, &pl, &plen);
    if (err != FASTCHG_OK) { return err; }
    if (mtype == UFCS_MTYPE_CTRL && (cmd == UFCS_CTRL_ACCEPT || cmd == UFCS_CTRL_POWER_READY)) {
        eng->current_mv = (uint16_t)mv; eng->current_ma = (uint16_t)ma;
        eng->target_mv = (uint16_t)mv;  eng->target_ma = (uint16_t)ma;
        eng->ov.ufcs.wdt_ts_ms = dpdm_now(eng);
        return FASTCHG_OK;
    }
    if (mtype == UFCS_MTYPE_DATA && cmd == UFCS_DATA_POWER_CHANGE && plen >= 6u) {
        eng->current_mv = (uint16_t)((((uint16_t)pl[0] << 8) | pl[1]) * 10u);
        eng->current_ma = (uint16_t)((((uint16_t)pl[2] << 8) | pl[3]) * 10u);
        return FASTCHG_OK;
    }
    return FASTCHG_ERR_REJECTED;
}

fastchg_err_t dpdm_sink_ufcs_query_info(dpdm_engine_t *eng) {
#if !FASTCHG_ENABLE_UFCS_INFO
    (void)eng; return FASTCHG_ERR_NO_SUPPORT;
#else
    uint8_t rx[64]; uint16_t rlen = 0u;
    uint8_t addr, mnum, ver, mtype, cmd, plen;
    const uint8_t *pl;
    if (!eng || eng->state != DPDM_STATE_UFCS_ACTIVE) { return FASTCHG_ERR_NOT_READY; }
    if (ufcs_tx_rx(eng, UFCS_MTYPE_CTRL, UFCS_CTRL_GET_DEV_INFO, NULL, 0u, rx, (uint16_t)sizeof(rx), &rlen) == FASTCHG_OK &&
        dpdm_ufcs_decode_frame(rx, rlen, &addr, &mnum, &ver, &mtype, &cmd, &pl, &plen) == FASTCHG_OK &&
        cmd == UFCS_DATA_DEV_INFO && plen >= 4u) {
        eng->ov.ufcs.dev_vid = (uint16_t)(((uint16_t)pl[2] << 8) | pl[3]);
    }
    if (ufcs_tx_rx(eng, UFCS_MTYPE_CTRL, UFCS_CTRL_GET_CABLE, NULL, 0u, rx, (uint16_t)sizeof(rx), &rlen) == FASTCHG_OK &&
        dpdm_ufcs_decode_frame(rx, rlen, &addr, &mnum, &ver, &mtype, &cmd, &pl, &plen) == FASTCHG_OK &&
        cmd == UFCS_DATA_CABLE_INFO && plen >= 4u) {
        eng->ov.ufcs.cable_max_ma = (uint16_t)((((uint16_t)pl[2] << 8) | pl[3]) * 10u);
    }
    return FASTCHG_OK;
#endif
}

fastchg_err_t dpdm_sink_ufcs_exit(dpdm_engine_t *eng) {
    uint8_t rx[16]; uint16_t rlen = 0u;
    if (!eng || eng->state != DPDM_STATE_UFCS_ACTIVE) { return FASTCHG_OK; }
    (void)ufcs_tx_rx(eng, UFCS_MTYPE_CTRL, UFCS_CTRL_EXIT, NULL, 0u, rx, (uint16_t)sizeof(rx), &rlen);
    dpdm_reset(eng);
    return FASTCHG_OK;
}

fastchg_err_t dpdm_source_handle_ufcs_rx(dpdm_engine_t *eng, const uint8_t *frame, uint16_t len) {
#if !FASTCHG_ENABLE_UFCS_SOURCE
    (void)eng; (void)frame; (void)len; return FASTCHG_ERR_NO_SUPPORT;
#else
    uint8_t addr, mnum, ver, mtype, cmd, plen;
    const uint8_t *pl;
    uint8_t resp[64]; uint16_t rlen = 0u;
    fastchg_err_t err;

    if (!eng || !eng->hw || !eng->hw->uart_tx) { return FASTCHG_ERR_INVALID_ARG; }
    err = dpdm_ufcs_decode_frame(frame, len, &addr, &mnum, &ver, &mtype, &cmd, &pl, &plen);
    if (err != FASTCHG_OK) { return err; }
    if (mtype == UFCS_MTYPE_CTRL && cmd == UFCS_CTRL_PING) {
        rlen = dpdm_ufcs_encode_frame(resp, (uint16_t)sizeof(resp), UFCS_ADDR_SINK, mnum,
                                      eng->ov.ufcs.ver, UFCS_MTYPE_CTRL, UFCS_CTRL_ACK, NULL, 0u);
    } else if (mtype == UFCS_MTYPE_CTRL && cmd == UFCS_CTRL_GET_OUT_CAP) {
        uint8_t caps[16]; memset(caps, 0, sizeof(caps));
        caps[0] = (uint8_t)(340u >> 8); caps[1] = (uint8_t)(340u & 0xFFu);
        caps[2] = (uint8_t)(550u >> 8); caps[3] = (uint8_t)(550u & 0xFFu);
        caps[4] = 50u; caps[5] = (uint8_t)(300u >> 8); caps[6] = (uint8_t)(300u & 0xFFu);
        caps[8] = (uint8_t)(550u >> 8); caps[9] = (uint8_t)(550u & 0xFFu);
        caps[10] = (uint8_t)(1100u >> 8); caps[11] = (uint8_t)(1100u & 0xFFu);
        caps[12] = 50u; caps[13] = (uint8_t)(360u >> 8); caps[14] = (uint8_t)(360u & 0xFFu);
        rlen = dpdm_ufcs_encode_frame(resp, (uint16_t)sizeof(resp), UFCS_ADDR_SINK, mnum,
                                      eng->ov.ufcs.ver, UFCS_MTYPE_DATA, UFCS_DATA_OUT_CAP, caps, 16u);
    } else if (mtype == UFCS_MTYPE_DATA && cmd == UFCS_DATA_REQUEST && plen >= 5u) {
        uint32_t req_mv = (uint32_t)(((uint16_t)pl[1] << 8) | pl[2]) * 10u;
        uint32_t req_ma = (uint32_t)(((uint16_t)pl[3] << 8) | pl[4]) * 10u;
        if (eng->limits) {
            if (req_mv > eng->limits->source_max_mv) { req_mv = eng->limits->source_max_mv; }
            if (req_ma > eng->limits->source_max_ma) { req_ma = eng->limits->source_max_ma; }
        }
        if (eng->pwr && eng->pwr->set_vbus_target) { (void)eng->pwr->set_vbus_target(eng->pwr->ctx, req_mv, req_ma, 15u); }
        eng->current_mv = (uint16_t)req_mv; eng->current_ma = (uint16_t)req_ma;
        rlen = dpdm_ufcs_encode_frame(resp, (uint16_t)sizeof(resp), UFCS_ADDR_SINK, mnum,
                                      eng->ov.ufcs.ver, UFCS_MTYPE_CTRL, UFCS_CTRL_POWER_READY, NULL, 0u);
    } else {
        rlen = dpdm_ufcs_encode_frame(resp, (uint16_t)sizeof(resp), UFCS_ADDR_SINK, mnum,
                                      eng->ov.ufcs.ver, UFCS_MTYPE_CTRL, UFCS_CTRL_ACK, NULL, 0u);
    }
    return (rlen > 0u) ? eng->hw->uart_tx(eng->hw->ctx, resp, rlen) : FASTCHG_ERR_OVERFLOW;
#endif
}

fastchg_err_t dpdm_source_ufcs_push_power_change(dpdm_engine_t *eng, uint32_t max_mv, uint32_t max_ma) {
#if !FASTCHG_ENABLE_UFCS_SOURCE
    (void)eng; (void)max_mv; (void)max_ma; return FASTCHG_ERR_NO_SUPPORT;
#else
    uint8_t pc[6], frame[32]; uint16_t flen;
    if (!eng || eng->state != DPDM_STATE_SRC_UFCS_ACTIVE || !eng->hw || !eng->hw->uart_tx) { return FASTCHG_ERR_NOT_READY; }
    if (eng->limits) {
        if (max_mv > eng->limits->source_max_mv) { max_mv = eng->limits->source_max_mv; }
        if (max_ma > eng->limits->source_max_ma) { max_ma = eng->limits->source_max_ma; }
    }
    memset(pc, 0, sizeof(pc));
    pc[0] = (uint8_t)((max_mv / 10u) >> 8); pc[1] = (uint8_t)((max_mv / 10u) & 0xFFu);
    pc[2] = (uint8_t)((max_ma / 10u) >> 8); pc[3] = (uint8_t)((max_ma / 10u) & 0xFFu);
    flen = dpdm_ufcs_encode_frame(frame, (uint16_t)sizeof(frame), UFCS_ADDR_SINK,
                                  eng->ov.ufcs.msg_num, eng->ov.ufcs.ver,
                                  UFCS_MTYPE_DATA, UFCS_DATA_POWER_CHANGE, pc, 6u);
    eng->ov.ufcs.msg_num = (uint8_t)((eng->ov.ufcs.msg_num + 1u) & 0x0Fu);
    if (flen == 0u) { return FASTCHG_ERR_OVERFLOW; }
    eng->current_mv = (uint16_t)max_mv; eng->current_ma = (uint16_t)max_ma;
    return eng->hw->uart_tx(eng->hw->ctx, frame, flen);
#endif
}
#endif

#if FASTCHG_ENABLE_AFC_FCP
fastchg_err_t dpdm_sink_afc_request(dpdm_engine_t *eng, uint32_t mv) {
#if !FASTCHG_ENABLE_AFC
    (void)eng; (void)mv; return FASTCHG_ERR_NO_SUPPORT;
#else
    uint8_t tx[1], rx[8]; uint16_t rlen = 0u;
    fastchg_err_t err;
    if (!eng || !eng->hw || !eng->hw->onewire_xfer) { return FASTCHG_ERR_NOT_READY; }
    if (eng->limits && mv > eng->limits->sink_max_mv) { mv = eng->limits->sink_max_mv; }
    err = dpdm_check_and_lock(eng, FASTCHG_PROTO_AFC);
    if (err != FASTCHG_OK) { return err; }
    if (eng->hw->set_mode) { (void)eng->hw->set_mode(eng->hw->ctx, FASTCHG_DPDM_MODE_PULSE_1WIRE); }
    if (eng->hw->set_comp_thresh_mv) { (void)eng->hw->set_comp_thresh_mv(eng->hw->ctx, 1200u); }
    tx[0] = (mv >= 12000u) ? 0x76u : 0x46u;
    err = eng->hw->onewire_xfer(eng->hw->ctx, tx, 1u, rx, (uint16_t)sizeof(rx), &rlen, AFC_FCP_UI_US);
    if (err != FASTCHG_OK || rlen == 0u) { dpdm_reset(eng); return (err != FASTCHG_OK) ? err : FASTCHG_ERR_TIMEOUT; }
    eng->active_proto = FASTCHG_PROTO_AFC; eng->state = DPDM_STATE_AFC_ACTIVE;
    eng->current_mv = (mv >= 12000u) ? 12000u : 9000u;
    eng->current_ma = (mv >= 12000u) ? 2100u : 1670u;
    return FASTCHG_OK;
#endif
}

fastchg_err_t dpdm_sink_fcp_request(dpdm_engine_t *eng, uint32_t mv) {
#if !FASTCHG_ENABLE_FCP
    (void)eng; (void)mv; return FASTCHG_ERR_NO_SUPPORT;
#else
    uint8_t tx[4], rx[8]; uint16_t rlen = 0u;
    fastchg_err_t err;
    if (!eng || !eng->hw || !eng->hw->onewire_xfer) { return FASTCHG_ERR_NOT_READY; }
    if (eng->limits && mv > eng->limits->sink_max_mv) { mv = eng->limits->sink_max_mv; }
    err = dpdm_check_and_lock(eng, FASTCHG_PROTO_FCP);
    if (err != FASTCHG_OK) { return err; }
    if (eng->hw->set_mode) { (void)eng->hw->set_mode(eng->hw->ctx, FASTCHG_DPDM_MODE_PULSE_1WIRE); }
    if (eng->hw->set_comp_thresh_mv) { (void)eng->hw->set_comp_thresh_mv(eng->hw->ctx, 1200u); }
    tx[0] = 0x0Cu; tx[1] = 0x2Cu; tx[2] = (uint8_t)(mv / 100u);
    tx[3] = fastchg_crc8_custom(0x07u, 0x00u, tx, 3u);
    err = eng->hw->onewire_xfer(eng->hw->ctx, tx, 4u, rx, (uint16_t)sizeof(rx), &rlen, AFC_FCP_UI_US);
    if (err != FASTCHG_OK || rlen == 0u || rx[0] != 0x08u) { dpdm_reset(eng); return (err != FASTCHG_OK) ? err : FASTCHG_ERR_REJECTED; }
    eng->active_proto = FASTCHG_PROTO_FCP; eng->state = DPDM_STATE_FCP_ACTIVE;
    eng->current_mv = (uint16_t)mv; eng->current_ma = 2000u;
    return FASTCHG_OK;
#endif
}
#endif

#if FASTCHG_ENABLE_MTK_PE
fastchg_err_t dpdm_sink_mtk_pe_request(dpdm_engine_t *eng, uint32_t mv, bool pe20) {
#if !FASTCHG_ENABLE_MTK_PE11
    if (!pe20) { (void)eng; (void)mv; return FASTCHG_ERR_NO_SUPPORT; }
#endif
#if !FASTCHG_ENABLE_MTK_PE20
    if (pe20) { (void)eng; (void)mv; return FASTCHG_ERR_NO_SUPPORT; }
#endif
    if (!eng || !eng->pwr || !eng->pwr->pulse_load) { return FASTCHG_ERR_NOT_READY; }
    if (eng->limits && mv > eng->limits->sink_max_mv) { mv = eng->limits->sink_max_mv; }
    if (eng->interlock) {
        fastchg_err_t err = fastchg_interlock_check_mtk_pe(eng->interlock);
        if (err != FASTCHG_OK) { return err; }
    }
    memset(&eng->ov, 0, sizeof(eng->ov));
    eng->ov.mtk_pe.is_pe20 = pe20;
    eng->ov.mtk_pe.pulse_idx = 0u;
    if (!pe20) {
        uint8_t steps = (mv >= 12000u) ? 3u : (mv >= 9000u) ? 2u : 1u;
        eng->ov.mtk_pe.pulse_total = (uint8_t)(steps * 6u);
        eng->active_proto = FASTCHG_PROTO_MTK_PE_1_1;
    } else {
        eng->ov.mtk_pe.pe20_code = (mv > 5500u) ? (uint8_t)((mv - 5500u) / 500u) : 0u;
        eng->ov.mtk_pe.pulse_total = 5u;
        eng->active_proto = FASTCHG_PROTO_MTK_PE_2_0;
    }
    eng->target_mv = (uint16_t)mv;
    eng->ov.mtk_pe.next_pulse_ms = dpdm_now(eng);
    eng->state = DPDM_STATE_MTK_PE_PULSING;
    return FASTCHG_OK;
}
#endif

fastchg_err_t dpdm_source_start(dpdm_engine_t *eng, fastchg_proto_t adv_proto) {
#if !FASTCHG_ENABLE_DPDM_SOURCE
    (void)eng; (void)adv_proto; return FASTCHG_ERR_NO_SUPPORT;
#else
    if (!eng || !eng->hw) { return FASTCHG_ERR_INVALID_ARG; }
    dpdm_reset(eng);
    eng->role = FASTCHG_ROLE_SOURCE;
    eng->src_adv_proto = (uint8_t)adv_proto;
    eng->active_proto = (uint8_t)adv_proto;
    if (eng->mux && eng->mux->set_channel) { (void)eng->mux->set_channel(eng->mux->ctx, FASTCHG_MUX_CH0_MCU); }
    if (eng->interlock && fastchg_interlock_has(eng->interlock, FASTCHG_LOCK_PD_ACTIVE)) {
        return FASTCHG_ERR_INTERLOCK;
    }
    if (adv_proto == FASTCHG_PROTO_BC12_DCP || adv_proto == FASTCHG_PROTO_QC2_0 ||
        adv_proto == FASTCHG_PROTO_QC3_0 || adv_proto == FASTCHG_PROTO_QC3_PLUS) {
        uint16_t slew = (eng->limits && eng->limits->slew_mv_per_ms > 0u) ? eng->limits->slew_mv_per_ms : 15u;
        if (eng->hw->set_mode) { (void)eng->hw->set_mode(eng->hw->ctx, FASTCHG_DPDM_MODE_DAC_ADC); }
        if (eng->hw->set_dp_mv) { (void)eng->hw->set_dp_mv(eng->hw->ctx, 600); }
        if (eng->hw->set_dm_mv) { (void)eng->hw->set_dm_mv(eng->hw->ctx, 600); }
        if (eng->pwr && eng->pwr->set_vbus_target) { (void)eng->pwr->set_vbus_target(eng->pwr->ctx, 5000u, 3000u, slew); }
        eng->state = DPDM_STATE_SRC_BC12_DCP;
        eng->current_mv = 5000u; eng->current_ma = 3000u;
        eng->state_ts_ms = dpdm_now(eng);
#if FASTCHG_ENABLE_QC
        eng->ov.qc.qc_hold_start_ms = 0u; eng->ov.qc.dm_mirrored = false; eng->ov.qc.continuous = false;
#endif
        return FASTCHG_OK;
    }
#if FASTCHG_ENABLE_UFCS
    if (adv_proto == FASTCHG_PROTO_UFCS_1_0 || adv_proto == FASTCHG_PROTO_UFCS_2_0) {
        eng->ov.ufcs.ver = (adv_proto == FASTCHG_PROTO_UFCS_2_0) ? UFCS_VER_2_0 : UFCS_VER_1_0;
        if (eng->hw->set_mode) { (void)eng->hw->set_mode(eng->hw->ctx, FASTCHG_DPDM_MODE_UFCS_UART); }
        eng->state = DPDM_STATE_SRC_UFCS_ACTIVE;
        return FASTCHG_OK;
    }
#endif
    if (eng->hw->set_mode) { (void)eng->hw->set_mode(eng->hw->ctx, FASTCHG_DPDM_MODE_DAC_ADC); }
    if (adv_proto == FASTCHG_PROTO_APPLE_2P4A) {
        if (eng->hw->set_dp_mv) { (void)eng->hw->set_dp_mv(eng->hw->ctx, 2700); }
        if (eng->hw->set_dm_mv) { (void)eng->hw->set_dm_mv(eng->hw->ctx, 2700); }
    } else if (adv_proto == FASTCHG_PROTO_SAMSUNG_2A) {
        if (eng->hw->set_dp_mv) { (void)eng->hw->set_dp_mv(eng->hw->ctx, 1200); }
        if (eng->hw->set_dm_mv) { (void)eng->hw->set_dm_mv(eng->hw->ctx, 1200); }
    } else {
        if (eng->hw->set_dp_mv) { (void)eng->hw->set_dp_mv(eng->hw->ctx, 600); }
        if (eng->hw->set_dm_mv) { (void)eng->hw->set_dm_mv(eng->hw->ctx, 600); }
    }
    eng->state = DPDM_STATE_SRC_LEGACY_ADV;
    return FASTCHG_OK;
#endif
}

void dpdm_tick(dpdm_engine_t *eng, uint32_t now_ms) {
    uint32_t dp_mv = 0u, dm_mv = 0u;
    if (!eng || !eng->hw) { return; }

    switch (eng->state) {
#if FASTCHG_ENABLE_BC12_LEGACY
        case DPDM_STATE_BC12_PRI_WAIT:
            if ((now_ms - eng->state_ts_ms) >= BC12_PRI_WAIT_MS) {
                if (eng->hw->read_dpdm_mv) { (void)eng->hw->read_dpdm_mv(eng->hw->ctx, &dp_mv, &dm_mv); }
                if (dm_mv < 300u) {
                    eng->active_proto = FASTCHG_PROTO_BC12_SDP; eng->current_ma = 500u; eng->state = DPDM_STATE_IDLE;
                    if (eng->hw->set_mode) { (void)eng->hw->set_mode(eng->hw->ctx, FASTCHG_DPDM_MODE_HIZ); }
                    if (eng->mux && eng->mux->set_channel) { (void)eng->mux->set_channel(eng->mux->ctx, FASTCHG_MUX_CH1_USB_HUB); }
                    if (eng->interlock) { fastchg_interlock_set(eng->interlock, FASTCHG_LOCK_USB_HUB); }
                } else {
                    if (eng->hw->set_dp_mv) { (void)eng->hw->set_dp_mv(eng->hw->ctx, -1); }
                    if (eng->hw->set_dm_mv) { (void)eng->hw->set_dm_mv(eng->hw->ctx, 600); }
                    eng->state = DPDM_STATE_BC12_SEC_WAIT; eng->state_ts_ms = now_ms;
                }
            }
            break;
        case DPDM_STATE_BC12_SEC_WAIT:
            if ((now_ms - eng->state_ts_ms) >= BC12_SEC_WAIT_MS) {
                if (eng->hw->read_dpdm_mv) { (void)eng->hw->read_dpdm_mv(eng->hw->ctx, &dp_mv, &dm_mv); }
                if (eng->hw->set_dm_mv) { (void)eng->hw->set_dm_mv(eng->hw->ctx, -1); }
                if (dp_mv < 300u || (eng->hw->usb_sof_detected && eng->hw->usb_sof_detected(eng->hw->ctx))) {
                    eng->active_proto = FASTCHG_PROTO_BC12_CDP; eng->current_ma = 1500u;
                    if (eng->hw->set_mode) { (void)eng->hw->set_mode(eng->hw->ctx, FASTCHG_DPDM_MODE_HIZ); }
                    if (eng->mux && eng->mux->set_channel) { (void)eng->mux->set_channel(eng->mux->ctx, FASTCHG_MUX_CH1_USB_HUB); }
                    if (eng->interlock) { fastchg_interlock_set(eng->interlock, FASTCHG_LOCK_USB_HUB); }
                } else {
                    eng->active_proto = FASTCHG_PROTO_BC12_DCP; eng->current_ma = 1500u;
                }
                eng->state = DPDM_STATE_IDLE;
            }
            break;
#endif
#if FASTCHG_ENABLE_QC
        case DPDM_STATE_QC_HOLD_WAIT:
            if ((now_ms - eng->state_ts_ms) >= QC_HOLD_WAIT_MS) {
                if (eng->hw->read_dpdm_mv) { (void)eng->hw->read_dpdm_mv(eng->hw->ctx, &dp_mv, &dm_mv); }
                if (dm_mv < 300u) { eng->state = DPDM_STATE_QC_READY; eng->active_proto = FASTCHG_PROTO_QC2_0; eng->current_mv = 5000u; }
                else { dpdm_reset(eng); }
            }
            break;
        case DPDM_STATE_QC_READY:
            if (eng->ov.qc.pulses_pending != 0 && (now_ms - eng->ov.qc.last_pulse_ms) >= QC_PULSE_GAP_MS) {
                uint16_t step = eng->ov.qc.is_qc3_plus ? 20u : 200u;
                bool inc = (eng->ov.qc.pulses_pending > 0);
                if (eng->hw->qc_pulse) { (void)eng->hw->qc_pulse(eng->hw->ctx, inc, 1000u); }
                if (inc) { eng->ov.qc.pulses_pending--; eng->current_mv = (uint16_t)(eng->current_mv + step); }
                else { eng->ov.qc.pulses_pending++; if (eng->current_mv > step) { eng->current_mv = (uint16_t)(eng->current_mv - step); } }
                eng->ov.qc.last_pulse_ms = now_ms;
            }
            break;
#endif
#if FASTCHG_ENABLE_UFCS
        case DPDM_STATE_UFCS_ACTIVE:
            if ((now_ms - eng->ov.ufcs.wdt_ts_ms) >= (uint32_t)(eng->ov.ufcs.wdt_ms / 2u)) {
                uint8_t rx[32]; uint16_t rlen = 0u;
                eng->ov.ufcs.wdt_ts_ms = now_ms;
                (void)ufcs_tx_rx(eng, UFCS_MTYPE_CTRL, UFCS_CTRL_GET_SRC_INFO, NULL, 0u, rx, (uint16_t)sizeof(rx), &rlen);
            }
            break;
#endif
#if FASTCHG_ENABLE_MTK_PE
        case DPDM_STATE_MTK_PE_PULSING:
            if ((int32_t)(now_ms - eng->ov.mtk_pe.next_pulse_ms) >= 0) {
                static const uint16_t pe11_pat[6] = { 100u, 100u, 300u, 300u, 300u, 500u };
                uint16_t dur;
                if (!eng->ov.mtk_pe.is_pe20) {
                    dur = pe11_pat[eng->ov.mtk_pe.pulse_idx % 6u];
                    (void)eng->pwr->pulse_load(eng->pwr->ctx, 350u, dur);
                } else {
                    uint8_t bit = (uint8_t)((eng->ov.mtk_pe.pe20_code >> (4u - eng->ov.mtk_pe.pulse_idx)) & 1u);
                    dur = bit ? 100u : 50u;
                    (void)eng->pwr->pulse_load(eng->pwr->ctx, 400u, dur);
                }
                eng->ov.mtk_pe.pulse_idx++;
                eng->ov.mtk_pe.next_pulse_ms = now_ms + dur + 10u;
                if (eng->ov.mtk_pe.pulse_idx >= eng->ov.mtk_pe.pulse_total) {
                    eng->current_mv = eng->target_mv; eng->state = DPDM_STATE_MTK_PE_ACTIVE;
                }
            }
            break;
#endif
        case DPDM_STATE_SRC_LEGACY_ADV:
            if (eng->hw->read_dpdm_mv && eng->pwr && eng->pwr->set_vbus_target) {
                uint32_t max_mv = (eng->limits && eng->limits->source_max_mv > 0u) ? eng->limits->source_max_mv : 20000u;
                (void)eng->hw->read_dpdm_mv(eng->hw->ctx, &dp_mv, &dm_mv);
                if (dp_mv > 2500u && dm_mv >= 400u && dm_mv <= 1000u && eng->current_mv != 9000u && max_mv >= 9000u) {
                    eng->current_mv = 9000u;
                    (void)eng->pwr->set_vbus_target(eng->pwr->ctx, 9000u, 2000u, 15u);
                } else if (dp_mv >= 400u && dp_mv <= 1000u && dm_mv >= 400u && dm_mv <= 1000u &&
                           eng->current_mv != 12000u && eng->src_adv_proto == FASTCHG_PROTO_QC2_0 && max_mv >= 12000u) {
                    eng->current_mv = 12000u;
                    (void)eng->pwr->set_vbus_target(eng->pwr->ctx, 12000u, 1500u, 15u);
                }
            }
            break;
        case DPDM_STATE_SRC_BC12_DCP:
            if (eng->interlock && fastchg_interlock_has(eng->interlock, FASTCHG_LOCK_PD_ACTIVE)) {
                dpdm_reset(eng); break;
            }
            if (eng->hw && eng->hw->read_dpdm_mv) {
                dp_mv = 0u; dm_mv = 0u;
                (void)eng->hw->read_dpdm_mv(eng->hw->ctx, &dp_mv, &dm_mv);
                if (dp_mv >= 400u && dp_mv <= 800u) {
#if FASTCHG_ENABLE_QC
                    if (!eng->ov.qc.dm_mirrored) {
                        if (eng->hw->set_dm_mv) { (void)eng->hw->set_dm_mv(eng->hw->ctx, 600); }
                        eng->ov.qc.dm_mirrored = true;
                        eng->ov.qc.qc_hold_start_ms = now_ms;
                        eng->active_proto = FASTCHG_PROTO_BC12_DCP;
                    } else if ((now_ms - eng->ov.qc.qc_hold_start_ms) >= 1250u) {
                        if (eng->hw->set_dp_mv) { (void)eng->hw->set_dp_mv(eng->hw->ctx, -1); }
                        if (eng->hw->set_dm_mv) { (void)eng->hw->set_dm_mv(eng->hw->ctx, 0); }
                        eng->state = DPDM_STATE_SRC_QC_READY;
                        eng->active_proto = FASTCHG_PROTO_QC2_0;
                    }
#else
                    if (eng->hw->set_dm_mv) { (void)eng->hw->set_dm_mv(eng->hw->ctx, 600); }
                    eng->active_proto = FASTCHG_PROTO_BC12_DCP;
#endif
                } else {
#if FASTCHG_ENABLE_QC
                    eng->ov.qc.dm_mirrored = false;
#endif
                }
            }
            break;
#if FASTCHG_ENABLE_QC
        case DPDM_STATE_SRC_QC_READY:
            if (eng->interlock && fastchg_interlock_has(eng->interlock, FASTCHG_LOCK_PD_ACTIVE)) {
                dpdm_reset(eng); break;
            }
            if (eng->hw && eng->hw->read_dpdm_mv) {
                uint32_t tgt_mv = 0u;
                dp_mv = 0u; dm_mv = 0u;
                (void)eng->hw->read_dpdm_mv(eng->hw->ctx, &dp_mv, &dm_mv);
                if (dp_mv >= 400u && dp_mv <= 800u && dm_mv >= 2700u) {
                    eng->ov.qc.continuous = true;
                    eng->active_proto = FASTCHG_PROTO_QC3_0;
                } else {
                    eng->ov.qc.continuous = false;
                    if (dp_mv >= 2700u && dm_mv >= 400u && dm_mv <= 800u) { tgt_mv = 9000u; }
                    else if (dp_mv >= 400u && dp_mv <= 800u && dm_mv >= 400u && dm_mv <= 800u) { tgt_mv = 12000u; }
                    else if (dp_mv >= 2700u && dm_mv >= 2700u) { tgt_mv = 20000u; }
                    else if (dp_mv >= 400u && dp_mv <= 800u && dm_mv < 300u) { tgt_mv = 5000u; }
                    if (tgt_mv > 0u && tgt_mv != eng->current_mv) {
                        if (eng->limits && eng->limits->source_max_mv > 0u && tgt_mv > eng->limits->source_max_mv) {
                            tgt_mv = eng->limits->source_max_mv;
                        }
                        eng->current_mv = (uint16_t)tgt_mv;
                        eng->active_proto = FASTCHG_PROTO_QC2_0;
                        if (eng->pwr && eng->pwr->set_vbus_target) {
                            uint16_t slew = (eng->limits && eng->limits->slew_mv_per_ms > 0u) ? eng->limits->slew_mv_per_ms : 15u;
                            (void)eng->pwr->set_vbus_target(eng->pwr->ctx, tgt_mv, 3000u, slew);
                        }
                    }
                }
            }
            break;
#endif
        default: break;
    }
}

#else
typedef int fastchg_dpdm_disabled_t;
#endif
