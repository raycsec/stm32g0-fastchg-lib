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

#if FASTCHG_ENABLE_BC12_LEGACY || FASTCHG_ENABLE_QC || FASTCHG_ENABLE_UFCS || FASTCHG_ENABLE_MTK_PE || FASTCHG_ENABLE_DPDM_SOURCE
static uint32_t dpdm_now(const dpdm_engine_t *eng) {
    return (eng->time_ops && eng->time_ops->now_ms) ? eng->time_ops->now_ms(eng->time_ops->ctx) : 0u;
}
#endif

#if FASTCHG_ENABLE_DPDM_SOURCE
static void dpdm_clamp_source_vi(const dpdm_engine_t *eng, uint32_t *mv, uint32_t *ma) {
    if (!eng || !eng->limits || !mv || !ma) { return; }
    if (eng->limits->source_max_mv > 0u && *mv > eng->limits->source_max_mv) { *mv = eng->limits->source_max_mv; }
    if (eng->limits->source_max_ma > 0u && *ma > eng->limits->source_max_ma) { *ma = eng->limits->source_max_ma; }
    if (eng->limits->source_max_mw > 0u && *mv > 0u && (((uint64_t)(*mv) * (uint64_t)(*ma)) / 1000u) > eng->limits->source_max_mw) {
        *ma = (uint32_t)(((uint64_t)eng->limits->source_max_mw * 1000u) / (*mv));
    }
}
#endif

#if FASTCHG_ENABLE_QC || FASTCHG_ENABLE_UFCS || FASTCHG_ENABLE_AFC || FASTCHG_ENABLE_FCP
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
#endif

#if FASTCHG_ENABLE_UFCS
#if FASTCHG_ENABLE_UFCS_AUTH
static bool ct_memeq8(const uint8_t a[8], const uint8_t b[8]) {
    uint8_t diff = 0u, i;
    for (i = 0; i < 8u; ++i) { diff |= (uint8_t)(a[i] ^ b[i]); }
    return (diff == 0u);
}
#endif

uint16_t dpdm_ufcs_encode_frame(uint8_t *out, uint16_t max_len, uint8_t dev_addr,
                                uint8_t msg_num, uint8_t ver, uint8_t mtype,
                                uint8_t cmd, const uint8_t *payload, uint8_t plen) {
    uint16_t hdr;
    uint8_t mt = (uint8_t)(mtype & 7u);
    if (!out) { return 0u; }
    hdr = (uint16_t)(((uint16_t)(dev_addr & 7u) << 13) | ((uint16_t)(msg_num & 0x0Fu) << 9) |
                     ((uint16_t)(ver & 0x3Fu) << 3) | (uint16_t)mt);
    /* TTAF 083-2022 §5.3.2: Control frames omit Length byte (5B total) */
    if (mt == UFCS_MTYPE_CTRL) {
        if (max_len < 5u) { return 0u; }
        out[0] = UFCS_SYNC_BYTE; out[1] = (uint8_t)(hdr >> 8); out[2] = (uint8_t)(hdr & 0xFFu);
        out[3] = cmd;
        out[4] = fastchg_crc8_ufcs(&out[1], 3u);
        return 5u;
    }
    if (max_len < (uint16_t)(6u + plen) || (plen > 0u && !payload)) { return 0u; }
    out[0] = UFCS_SYNC_BYTE; out[1] = (uint8_t)(hdr >> 8); out[2] = (uint8_t)(hdr & 0xFFu);
    out[3] = cmd; out[4] = plen;
    if (plen > 0u) { memcpy(&out[5], payload, plen); }
    out[5u + plen] = fastchg_crc8_ufcs(&out[1], (size_t)(4u + plen));
    return (uint16_t)(6u + plen);
}

fastchg_err_t dpdm_ufcs_decode_frame(const uint8_t *in, uint16_t len, uint8_t *dev_addr,
                                     uint8_t *msg_num, uint8_t *ver, uint8_t *mtype,
                                     uint8_t *cmd, const uint8_t **payload, uint8_t *plen) {
    uint16_t hdr;
    uint8_t mt, pl, calc_crc;
    if (!in || len < 5u || in[0] != UFCS_SYNC_BYTE) { return FASTCHG_ERR_PROTOCOL; }
    hdr = (uint16_t)(((uint16_t)in[1] << 8) | in[2]);
    mt = (uint8_t)(hdr & 7u);
    if (mt == UFCS_MTYPE_CTRL) {
        calc_crc = fastchg_crc8_ufcs(&in[1], 3u);
        if (calc_crc != in[4]) { return FASTCHG_ERR_CRC; }
        if (dev_addr) { *dev_addr = (uint8_t)((hdr >> 13) & 7u); }
        if (msg_num)  { *msg_num  = (uint8_t)((hdr >> 9) & 0x0Fu); }
        if (ver)      { *ver      = (uint8_t)((hdr >> 3) & 0x3Fu); }
        if (mtype)    { *mtype    = mt; }
        if (cmd)      { *cmd      = in[3]; }
        if (payload)  { *payload  = NULL; }
        if (plen)     { *plen     = 0u; }
        return FASTCHG_OK;
    }
    if (len < 6u) { return FASTCHG_ERR_PROTOCOL; }
    pl = in[4];
    if (len < (uint16_t)(6u + pl)) { return FASTCHG_ERR_PROTOCOL; }
    calc_crc = fastchg_crc8_ufcs(&in[1], (size_t)(4u + pl));
    if (calc_crc != in[5u + pl]) { return FASTCHG_ERR_CRC; }
    if (dev_addr) { *dev_addr = (uint8_t)((hdr >> 13) & 7u); }
    if (msg_num)  { *msg_num  = (uint8_t)((hdr >> 9) & 0x0Fu); }
    if (ver)      { *ver      = (uint8_t)((hdr >> 3) & 0x3Fu); }
    if (mtype)    { *mtype    = mt; }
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
        fastchg_interlock_clear(eng->interlock, FASTCHG_LOCK_VBUS_RAMP);
        if (eng->interlock->arena_owner == FASTCHG_ARENA_NONE) {
            fastchg_interlock_clear(eng->interlock, FASTCHG_LOCK_DPDM_BUS);
            eng->interlock->dpdm_owner_proto = FASTCHG_PROTO_NONE;
        }
    }
    if (eng->hw && eng->hw->set_mode) { (void)eng->hw->set_mode(eng->hw->ctx, FASTCHG_DPDM_MODE_HIZ); }
}

#if FASTCHG_ENABLE_BC12_LEGACY
fastchg_err_t dpdm_sink_start_bc12(dpdm_engine_t *eng) {
    uint32_t dp_mv = 0u, dm_mv = 0u;
    fastchg_mux_channel_t ch = FASTCHG_MUX_CH0_MCU;
    bool sof = false;
    if (!eng || !eng->hw) { return FASTCHG_ERR_INVALID_ARG; }
    if (eng->mux && eng->mux->get_channel) { ch = eng->mux->get_channel(eng->mux->ctx); }
    if (eng->hw->usb_sof_detected) { sof = eng->hw->usb_sof_detected(eng->hw->ctx); }
    if (eng->interlock) {
        fastchg_err_t err = fastchg_interlock_check_dpdm_enter(eng->interlock, FASTCHG_PROTO_BC12_DCP, ch, sof);
        if (err != FASTCHG_OK) { return err; }
    }
    eng->role = FASTCHG_ROLE_SINK;
    if (eng->mux && eng->mux->set_channel) { (void)eng->mux->set_channel(eng->mux->ctx, FASTCHG_MUX_CH0_MCU); }
    if (eng->hw->set_mode) { (void)eng->hw->set_mode(eng->hw->ctx, FASTCHG_DPDM_MODE_DAC_ADC); }
    if (eng->hw->set_dp_mv) { (void)eng->hw->set_dp_mv(eng->hw->ctx, -1); }
    if (eng->hw->set_dm_mv) { (void)eng->hw->set_dm_mv(eng->hw->ctx, -1); }
#if FASTCHG_ENABLE_APPLE_SAMSUNG_2A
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
#else
    (void)dp_mv; (void)dm_mv;
#endif
    if (eng->interlock) {
        fastchg_interlock_set(eng->interlock, FASTCHG_LOCK_DPDM_BUS);
        eng->interlock->dpdm_owner_proto = FASTCHG_PROTO_BC12_DCP;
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
    if (eng->interlock && fastchg_interlock_has(eng->interlock, FASTCHG_LOCK_FAULT_OVP | FASTCHG_LOCK_PD_ACTIVE)) {
        return FASTCHG_ERR_INTERLOCK;
    }
    if (eng->state != DPDM_STATE_QC_READY) { return FASTCHG_ERR_NOT_READY; }
    if (eng->limits && eng->limits->sink_max_mv > 0u && eng->limits->sink_max_mv < 5000u) { return FASTCHG_ERR_INVALID_ARG; }
    if (eng->limits && eng->limits->sink_max_mv > 0u && mv > eng->limits->sink_max_mv) {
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
    eng->ov.qc.pulses_pending = 0;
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
    if (eng->interlock && fastchg_interlock_has(eng->interlock, FASTCHG_LOCK_FAULT_OVP | FASTCHG_LOCK_PD_ACTIVE)) {
        return FASTCHG_ERR_INTERLOCK;
    }
    if (eng->state != DPDM_STATE_QC_READY) { return FASTCHG_ERR_NOT_READY; }
    if (eng->limits) { fastchg_clamp_sink_vi(eng->limits, &mv, &ma_dummy); }
    if (mv < (is_qc3_plus ? 3300u : 3600u) || mv > 20000u) { return FASTCHG_ERR_INVALID_ARG; }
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
    if (eng->interlock && fastchg_interlock_has(eng->interlock, FASTCHG_LOCK_PD_ACTIVE | FASTCHG_LOCK_FAULT_OVP)) {
        return FASTCHG_ERR_INTERLOCK;
    }
    if (eng->state != DPDM_STATE_SRC_LEGACY_ADV && eng->state != DPDM_STATE_SRC_QC_READY && eng->state != DPDM_STATE_SRC_BC12_DCP) {
        return FASTCHG_ERR_NOT_READY;
    }
    if (eng->src_adv_proto != FASTCHG_PROTO_QC3_0 && eng->src_adv_proto != FASTCHG_PROTO_QC3_PLUS) { return FASTCHG_ERR_NO_SUPPORT; }
    if (is_qc3_plus && eng->src_adv_proto != FASTCHG_PROTO_QC3_PLUS) { is_qc3_plus = false; step = 200u; }
    {
        uint32_t min_mv = is_qc3_plus ? 3300u : 3600u;
        next_mv = inc ? ((uint32_t)eng->current_mv + step) : ((eng->current_mv > step) ? ((uint32_t)eng->current_mv - step) : min_mv);
        if (next_mv > max_mv) { next_mv = max_mv; }
        if (next_mv < min_mv) { next_mv = min_mv; }
    }
    {
        uint32_t ma_out = 3000u;
        uint16_t slew = (eng->limits && eng->limits->slew_mv_per_ms > 0u) ? eng->limits->slew_mv_per_ms : 15u;
        dpdm_clamp_source_vi(eng, &next_mv, &ma_out);
        if (eng->pwr && eng->pwr->set_vbus_target) {
            fastchg_err_t err = eng->pwr->set_vbus_target(eng->pwr->ctx, next_mv, ma_out, slew);
            if (err != FASTCHG_OK) { return err; }
        }
        eng->current_mv = (uint16_t)next_mv;
        eng->current_ma = (uint16_t)ma_out;
        eng->active_proto = is_qc3_plus ? FASTCHG_PROTO_QC3_PLUS : FASTCHG_PROTO_QC3_0;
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
    if (err != FASTCHG_OK || mtype != UFCS_MTYPE_CTRL || cmd != UFCS_CTRL_ACK) {
        dpdm_reset(eng); return (err != FASTCHG_OK) ? err : FASTCHG_ERR_REJECTED;
    }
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
            uint32_t min_v = (uint32_t)(((uint16_t)c[4] << 8) | c[5]) * 10u;
            uint32_t max_v = (uint32_t)(((uint16_t)c[6] << 8) | c[7]) * 10u;
            uint32_t max_i = (uint32_t)(((uint16_t)c[2] << 8) | c[3]) * 10u;
            uint8_t midx = (uint8_t)((c[0] >> 4) & 0x0Fu);
            eng->ov.ufcs.caps[i].mode_idx = (midx > 0u) ? midx : (uint8_t)(i + 1u);
            eng->ov.ufcs.caps[i].min_mv = (min_v > 0xFFFFu) ? 0xFFFFu : (uint16_t)min_v;
            eng->ov.ufcs.caps[i].max_mv = (max_v > 0xFFFFu) ? 0xFFFFu : (uint16_t)max_v;
            eng->ov.ufcs.caps[i].min_ma = (uint16_t)((uint16_t)c[1] * 10u);
            eng->ov.ufcs.caps[i].max_ma = (max_i > 0xFFFFu) ? 0xFFFFu : (uint16_t)max_i;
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
    uint8_t req[16], dom_in[9];
    uint8_t rx[64], exp[8];
    uint16_t rlen = 0u;
    uint8_t addr, mnum, ver, mtype, cmd, plen;
    const uint8_t *pl;
    uint32_t salt;
    fastchg_err_t err;

    if (!eng || eng->state != DPDM_STATE_UFCS_ACTIVE) { return FASTCHG_ERR_NOT_READY; }
    if (!eng->keys || !eng->keys->ufcs_key_loaded) { return FASTCHG_ERR_KEY_NOT_SET; }
    salt = dpdm_now(eng) ^ ((uint32_t)eng->ov.ufcs.msg_num << 24) ^ 0xA55A1234u;
    req[0] = (uint8_t)(salt & 0xFFu); req[1] = (uint8_t)((salt >> 8) & 0xFFu);
    req[2] = (uint8_t)((salt >> 16) & 0xFFu); req[3] = (uint8_t)((salt >> 24) & 0xFFu);
    req[4] = (uint8_t)(req[0] ^ 0x5Au); req[5] = (uint8_t)(req[1] ^ 0xA5u);
    req[6] = (uint8_t)(req[2] ^ 0x3Cu); req[7] = (uint8_t)(req[3] ^ 0xC3u);
    memcpy(dom_in, req, 8u); dom_in[8] = (uint8_t)'S';
    err = eng->keys->ufcs_sign_cb
              ? eng->keys->ufcs_sign_cb(eng->keys->ufcs_key, dom_in, 9u, &req[8], 8u, eng->keys->crypto_user_ctx)
              : fastchg_vendor_default_mac(eng->keys->ufcs_key, dom_in, 9u, &req[8], 8u);
    if (err != FASTCHG_OK) {
        volatile uint8_t *vp = dom_in; uint8_t k;
        for (k = 0; k < sizeof(dom_in); ++k) { vp[k] = 0u; }
        return err;
    }

    err = ufcs_tx_rx(eng, UFCS_MTYPE_DATA, UFCS_DATA_VERIFY_REQ, req, 16u, rx, (uint16_t)sizeof(rx), &rlen);
    if (err != FASTCHG_OK) {
        volatile uint8_t *vp = req; uint8_t k;
        for (k = 0; k < sizeof(req); ++k) { vp[k] = 0u; }
        vp = dom_in; for (k = 0; k < sizeof(dom_in); ++k) { vp[k] = 0u; }
        return err;
    }
    err = dpdm_ufcs_decode_frame(rx, rlen, &addr, &mnum, &ver, &mtype, &cmd, &pl, &plen);
    if (err != FASTCHG_OK || mtype != UFCS_MTYPE_DATA || cmd != UFCS_DATA_VERIFY_RESP || plen < 8u) {
        volatile uint8_t *vp = req; uint8_t k;
        for (k = 0; k < sizeof(req); ++k) { vp[k] = 0u; }
        vp = dom_in; for (k = 0; k < sizeof(dom_in); ++k) { vp[k] = 0u; }
        return FASTCHG_ERR_AUTH_FAIL;
    }

    dom_in[8] = (uint8_t)'R';
    err = eng->keys->ufcs_sign_cb
              ? eng->keys->ufcs_sign_cb(eng->keys->ufcs_key, dom_in, 9u, exp, 8u, eng->keys->crypto_user_ctx)
              : fastchg_vendor_default_mac(eng->keys->ufcs_key, dom_in, 9u, exp, 8u);
    {
        bool ok = (err == FASTCHG_OK && ct_memeq8(exp, pl));
        volatile uint8_t *ve = exp; uint8_t k;
        for (k = 0; k < 8u; ++k) { ve[k] = 0u; }
        ve = req; for (k = 0; k < sizeof(req); ++k) { ve[k] = 0u; }
        ve = dom_in; for (k = 0; k < sizeof(dom_in); ++k) { ve[k] = 0u; }
        if (!ok) { return FASTCHG_ERR_AUTH_FAIL; }
    }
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
    if (eng->interlock && fastchg_interlock_has(eng->interlock, FASTCHG_LOCK_FAULT_OVP | FASTCHG_LOCK_PD_ACTIVE)) {
        return FASTCHG_ERR_INTERLOCK;
    }
    if (mv == 0u || ma == 0u) { return FASTCHG_ERR_INVALID_ARG; }
    if (eng->limits) { fastchg_clamp_sink_vi(eng->limits, &mv, &ma); }
    /* UFCS 40W auth-free ceiling unless authenticated */
    if (mv == 0u) { return FASTCHG_ERR_INVALID_ARG; }
    if (!eng->ov.ufcs.authenticated && ((uint64_t)mv * ma) / 1000u > 40000u) {
        ma = 40000000u / mv;
    }
    for (i = 0; i < eng->ov.ufcs.cap_count; ++i) {
        if (mv >= eng->ov.ufcs.caps[i].min_mv && mv <= eng->ov.ufcs.caps[i].max_mv) {
            idx = eng->ov.ufcs.caps[i].mode_idx;
            if (ma > eng->ov.ufcs.caps[i].max_ma) { ma = eng->ov.ufcs.caps[i].max_ma; }
            break;
        }
    }
    /* T/TAF 083-2022 §7.2.4.2 Table 17: B55..52=ModeIdx, B31..16=ReqV(10mV), B15..0=ReqI(10mA) */
    memset(req, 0, sizeof(req));
    req[1] = (uint8_t)((idx & 0x0Fu) << 4);
    req[4] = (uint8_t)((mv / 10u) >> 8); req[5] = (uint8_t)((mv / 10u) & 0xFFu);
    req[6] = (uint8_t)((ma / 10u) >> 8); req[7] = (uint8_t)((ma / 10u) & 0xFFu);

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
        eng->target_mv = eng->current_mv; eng->target_ma = eng->current_ma;
        eng->ov.ufcs.wdt_ts_ms = dpdm_now(eng);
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
        mtype == UFCS_MTYPE_DATA && cmd == UFCS_DATA_DEV_INFO && plen >= 4u) {
        eng->ov.ufcs.dev_vid = (uint16_t)(((uint16_t)pl[2] << 8) | pl[3]);
    }
    if (ufcs_tx_rx(eng, UFCS_MTYPE_CTRL, UFCS_CTRL_GET_CABLE, NULL, 0u, rx, (uint16_t)sizeof(rx), &rlen) == FASTCHG_OK &&
        dpdm_ufcs_decode_frame(rx, rlen, &addr, &mnum, &ver, &mtype, &cmd, &pl, &plen) == FASTCHG_OK &&
        mtype == UFCS_MTYPE_DATA && cmd == UFCS_DATA_CABLE_INFO && plen >= 4u) {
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

#if FASTCHG_ENABLE_UFCS_SOURCE
static uint8_t dpdm_ufcs_build_source_caps(const dpdm_engine_t *eng, fastchg_ufcs_cap_t *out, uint8_t max_n) {
    /* Single source of truth: derive UFCS Output_Capabilities from hardware limits & auth ceiling */
    static const uint16_t band_min[4] = { 3400u, 5500u, 11000u, 21000u };
    static const uint16_t band_max[4] = { 5500u, 11000u, 21000u, 36000u };
    static const uint16_t band_cur[4] = { 3000u, 6000u, 6000u, 6000u };
    uint32_t lim_mv = (eng->limits && eng->limits->source_max_mv > 0u) ? eng->limits->source_max_mv : 11000u;
    uint32_t lim_ma = (eng->limits && eng->limits->source_max_ma > 0u) ? eng->limits->source_max_ma : 3600u;
    uint32_t lim_mw = (eng->limits && eng->limits->source_max_mw > 0u) ? eng->limits->source_max_mw : 40000u;
    uint8_t i, cnt = 0u;

    if (!eng->ov.ufcs.authenticated && lim_mw > 40000u) { lim_mw = 40000u; }
    if (lim_mv > 36000u) { lim_mv = 36000u; }
    if (lim_ma > 6000u)  { lim_ma = 6000u; }

    for (i = 0u; i < 4u && cnt < max_n; ++i) {
        uint32_t lo = band_min[i];
        uint32_t hi = (lim_mv < band_max[i]) ? lim_mv : band_max[i];
        uint32_t ma = (lim_ma < band_cur[i]) ? lim_ma : band_cur[i];
        uint32_t p_ma;
        if (lim_mv < lo || hi <= lo) { break; }
        p_ma = (uint32_t)(((uint64_t)lim_mw * 1000u) / hi);
        if (ma > p_ma) { ma = p_ma; }
        ma = (ma / 10u) * 10u;
        hi = (hi / 10u) * 10u;
        if (ma < 500u || hi <= lo) { break; }
        out[cnt].mode_idx = (uint8_t)(cnt + 1u);
        out[cnt].min_mv = (uint16_t)lo;
        out[cnt].max_mv = (uint16_t)hi;
        out[cnt].min_ma = 500u;
        out[cnt].max_ma = (uint16_t)ma;
        out[cnt].step_mv = 10u;
        out[cnt].step_ma = 10u;
        cnt++;
    }
    return cnt;
}
#endif

fastchg_err_t dpdm_source_handle_ufcs_rx(dpdm_engine_t *eng, const uint8_t *frame, uint16_t len) {
#if !FASTCHG_ENABLE_UFCS_SOURCE
    (void)eng; (void)frame; (void)len; return FASTCHG_ERR_NO_SUPPORT;
#else
    uint8_t addr, mnum, ver, mtype, cmd, plen;
    const uint8_t *pl;
    uint8_t resp[64]; uint16_t rlen = 0u;
    fastchg_err_t err;

    if (!eng || !eng->hw || !eng->hw->uart_tx) { return FASTCHG_ERR_INVALID_ARG; }
    if (eng->state != DPDM_STATE_SRC_UFCS_ACTIVE) { return FASTCHG_ERR_NOT_READY; }
    if (eng->interlock && fastchg_interlock_has(eng->interlock, FASTCHG_LOCK_FAULT_OVP | FASTCHG_LOCK_PD_ACTIVE)) {
        return FASTCHG_ERR_INTERLOCK;
    }
    err = dpdm_ufcs_decode_frame(frame, len, &addr, &mnum, &ver, &mtype, &cmd, &pl, &plen);
    if (err != FASTCHG_OK) { return err; }
    eng->ov.ufcs.wdt_ts_ms = dpdm_now(eng);
    if (mtype == UFCS_MTYPE_CTRL && cmd == UFCS_CTRL_PING) {
        rlen = dpdm_ufcs_encode_frame(resp, (uint16_t)sizeof(resp), UFCS_ADDR_SINK, mnum,
                                      eng->ov.ufcs.ver, UFCS_MTYPE_CTRL, UFCS_CTRL_ACK, NULL, 0u);
    } else if (mtype == UFCS_MTYPE_CTRL && cmd == UFCS_CTRL_GET_OUT_CAP) {
        fastchg_ufcs_cap_t src_caps[4];
        uint8_t caps[32];
        uint8_t cnt = dpdm_ufcs_build_source_caps(eng, src_caps, 4u);
        uint8_t i;
        memset(caps, 0, sizeof(caps));
        for (i = 0u; i < cnt; ++i) {
            uint8_t *e = &caps[(uint16_t)i * 8u];
            uint16_t min_i10 = (uint16_t)(src_caps[i].min_ma / 10u);
            uint16_t max_i10 = (uint16_t)(src_caps[i].max_ma / 10u);
            uint16_t min_v10 = (uint16_t)(src_caps[i].min_mv / 10u);
            uint16_t max_v10 = (uint16_t)(src_caps[i].max_mv / 10u);
            e[0] = (uint8_t)((src_caps[i].mode_idx & 0x0Fu) << 4);
            e[1] = (uint8_t)(min_i10 & 0xFFu);
            e[2] = (uint8_t)(max_i10 >> 8); e[3] = (uint8_t)(max_i10 & 0xFFu);
            e[4] = (uint8_t)(min_v10 >> 8); e[5] = (uint8_t)(min_v10 & 0xFFu);
            e[6] = (uint8_t)(max_v10 >> 8); e[7] = (uint8_t)(max_v10 & 0xFFu);
        }
        rlen = dpdm_ufcs_encode_frame(resp, (uint16_t)sizeof(resp), UFCS_ADDR_SINK, mnum,
                                      eng->ov.ufcs.ver, UFCS_MTYPE_DATA, UFCS_DATA_OUT_CAP,
                                      caps, (uint8_t)(cnt * 8u));
    } else if (mtype == UFCS_MTYPE_CTRL && (cmd == UFCS_CTRL_EXIT || cmd == UFCS_CTRL_SOFT_RESET)) {
        rlen = dpdm_ufcs_encode_frame(resp, (uint16_t)sizeof(resp), UFCS_ADDR_SINK, mnum,
                                      eng->ov.ufcs.ver, UFCS_MTYPE_CTRL, UFCS_CTRL_ACK, NULL, 0u);
        if (rlen > 0u) { (void)eng->hw->uart_tx(eng->hw->ctx, resp, rlen); }
        {
            uint32_t smv = 5000u, sma = 500u;
            uint16_t slew = (eng->limits && eng->limits->slew_mv_per_ms > 0u) ? eng->limits->slew_mv_per_ms : 15u;
            dpdm_clamp_source_vi(eng, &smv, &sma);
            if (eng->pwr && eng->pwr->set_vbus_target) {
                (void)eng->pwr->set_vbus_target(eng->pwr->ctx, smv, sma, slew);
            }
        }
        dpdm_reset(eng);
        return FASTCHG_OK;
    } else if (mtype == UFCS_MTYPE_DATA && cmd == UFCS_DATA_REQUEST) {
        fastchg_ufcs_cap_t src_caps[4];
        uint8_t cnt = dpdm_ufcs_build_source_caps(eng, src_caps, 4u);
        uint8_t mode_idx = (plen >= 8u) ? (uint8_t)((pl[1] >> 4) & 0x0Fu) : 0u;
        uint32_t req_mv = (plen >= 8u) ? ((uint32_t)(((uint16_t)pl[4] << 8) | pl[5]) * 10u) : 0u;
        uint32_t req_ma = (plen >= 8u) ? ((uint32_t)(((uint16_t)pl[6] << 8) | pl[7]) * 10u) : 0u;
        bool valid = false;
        if (plen >= 8u && mode_idx >= 1u && mode_idx <= cnt) {
            const fastchg_ufcs_cap_t *c = &src_caps[mode_idx - 1u];
            if (req_mv >= c->min_mv && req_mv <= c->max_mv &&
                req_ma >= c->min_ma && req_ma <= c->max_ma) {
                valid = true;
            }
        }
        if (!valid) {
            uint8_t ref_pl[4] = { 0u, 0u, 0u, 1u };
            rlen = dpdm_ufcs_encode_frame(resp, (uint16_t)sizeof(resp), UFCS_ADDR_SINK, mnum,
                                          eng->ov.ufcs.ver, UFCS_MTYPE_DATA, UFCS_DATA_REFUSE, ref_pl, 4u);
        } else {
            uint16_t slew = (eng->limits && eng->limits->slew_mv_per_ms > 0u) ? eng->limits->slew_mv_per_ms : 15u;
            if (eng->pwr && eng->pwr->set_vbus_target &&
                eng->pwr->set_vbus_target(eng->pwr->ctx, req_mv, req_ma, slew) != FASTCHG_OK) {
                uint8_t ref_pl[4] = { 0u, 0u, 0u, 2u };
                rlen = dpdm_ufcs_encode_frame(resp, (uint16_t)sizeof(resp), UFCS_ADDR_SINK, mnum,
                                              eng->ov.ufcs.ver, UFCS_MTYPE_DATA, UFCS_DATA_REFUSE, ref_pl, 4u);
            } else {
                eng->current_mv = (uint16_t)req_mv; eng->current_ma = (uint16_t)req_ma;
                rlen = dpdm_ufcs_encode_frame(resp, (uint16_t)sizeof(resp), UFCS_ADDR_SINK, mnum,
                                              eng->ov.ufcs.ver, UFCS_MTYPE_CTRL, UFCS_CTRL_POWER_READY, NULL, 0u);
            }
        }
    } else if (mtype == UFCS_MTYPE_DATA && cmd == UFCS_DATA_CFG_WDT) {
        if (plen < 2u) {
            uint8_t ref_pl[4] = { 0u, 0u, 0u, 1u };
            rlen = dpdm_ufcs_encode_frame(resp, (uint16_t)sizeof(resp), UFCS_ADDR_SINK, mnum,
                                          eng->ov.ufcs.ver, UFCS_MTYPE_DATA, UFCS_DATA_REFUSE, ref_pl, 4u);
        } else {
            uint16_t req_wdt = (uint16_t)(((uint16_t)pl[0] << 8) | pl[1]);
            if (req_wdt == 0u) { req_wdt = 5000u; }
            else if (req_wdt < 500u) { req_wdt = 500u; }
            else if (req_wdt > 15000u) { req_wdt = 15000u; }
            eng->ov.ufcs.wdt_ms = req_wdt;
            rlen = dpdm_ufcs_encode_frame(resp, (uint16_t)sizeof(resp), UFCS_ADDR_SINK, mnum,
                                          eng->ov.ufcs.ver, UFCS_MTYPE_CTRL, UFCS_CTRL_ACK, NULL, 0u);
        }
    } else if (mtype == UFCS_MTYPE_DATA && cmd == UFCS_DATA_VERIFY_REQ) {
#if FASTCHG_ENABLE_UFCS_AUTH
        if (plen >= 16u && eng->keys && eng->keys->ufcs_key_loaded) {
            uint8_t dom_in[9], sig[8], rsig[8];
            fastchg_err_t serr;
            memcpy(dom_in, pl, 8u); dom_in[8] = (uint8_t)'S';
            serr = eng->keys->ufcs_sign_cb
                       ? eng->keys->ufcs_sign_cb(eng->keys->ufcs_key, dom_in, 9u, sig, 8u, eng->keys->crypto_user_ctx)
                       : fastchg_vendor_default_mac(eng->keys->ufcs_key, dom_in, 9u, sig, 8u);
            if (serr == FASTCHG_OK && ct_memeq8(sig, &pl[8])) {
                dom_in[8] = (uint8_t)'R';
                serr = eng->keys->ufcs_sign_cb
                           ? eng->keys->ufcs_sign_cb(eng->keys->ufcs_key, dom_in, 9u, rsig, 8u, eng->keys->crypto_user_ctx)
                           : fastchg_vendor_default_mac(eng->keys->ufcs_key, dom_in, 9u, rsig, 8u);
                if (serr == FASTCHG_OK) {
                    eng->ov.ufcs.authenticated = true;
                    rlen = dpdm_ufcs_encode_frame(resp, (uint16_t)sizeof(resp), UFCS_ADDR_SINK, mnum,
                                                  eng->ov.ufcs.ver, UFCS_MTYPE_DATA, UFCS_DATA_VERIFY_RESP, rsig, 8u);
                } else {
                    uint8_t ref_pl[4] = { 0u, 0u, 0u, 3u };
                    eng->ov.ufcs.authenticated = false;
                    rlen = dpdm_ufcs_encode_frame(resp, (uint16_t)sizeof(resp), UFCS_ADDR_SINK, mnum,
                                                  eng->ov.ufcs.ver, UFCS_MTYPE_DATA, UFCS_DATA_REFUSE, ref_pl, 4u);
                }
            } else {
                uint8_t ref_pl[4] = { 0u, 0u, 0u, 3u };
                eng->ov.ufcs.authenticated = false;
                rlen = dpdm_ufcs_encode_frame(resp, (uint16_t)sizeof(resp), UFCS_ADDR_SINK, mnum,
                                              eng->ov.ufcs.ver, UFCS_MTYPE_DATA, UFCS_DATA_REFUSE, ref_pl, 4u);
            }
            {
                volatile uint8_t *vs = sig; uint8_t k;
                for (k = 0; k < 8u; ++k) { vs[k] = 0u; }
                vs = rsig; for (k = 0; k < 8u; ++k) { vs[k] = 0u; }
                vs = dom_in; for (k = 0; k < sizeof(dom_in); ++k) { vs[k] = 0u; }
            }
        } else
#endif
        {
            uint8_t ref_pl[4] = { 0u, 0u, 0u, 3u };
            rlen = dpdm_ufcs_encode_frame(resp, (uint16_t)sizeof(resp), UFCS_ADDR_SINK, mnum,
                                          eng->ov.ufcs.ver, UFCS_MTYPE_DATA, UFCS_DATA_REFUSE, ref_pl, 4u);
        }
    }
    else {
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
    if (max_mv == 0u || max_ma == 0u) { return FASTCHG_ERR_INVALID_ARG; }
    if (eng->interlock && fastchg_interlock_has(eng->interlock, FASTCHG_LOCK_FAULT_OVP | FASTCHG_LOCK_PD_ACTIVE)) {
        return FASTCHG_ERR_INTERLOCK;
    }
    dpdm_clamp_source_vi(eng, &max_mv, &max_ma);
    if (!eng->ov.ufcs.authenticated && (((uint64_t)max_mv * (uint64_t)max_ma) / 1000u) > 40000u) {
        max_ma = (uint32_t)(40000000u / max_mv);
    }
    memset(pc, 0, sizeof(pc));
    pc[0] = (uint8_t)((max_mv / 10u) >> 8); pc[1] = (uint8_t)((max_mv / 10u) & 0xFFu);
    pc[2] = (uint8_t)((max_ma / 10u) >> 8); pc[3] = (uint8_t)((max_ma / 10u) & 0xFFu);
    flen = dpdm_ufcs_encode_frame(frame, (uint16_t)sizeof(frame), UFCS_ADDR_SINK,
                                  eng->ov.ufcs.msg_num, eng->ov.ufcs.ver,
                                  UFCS_MTYPE_DATA, UFCS_DATA_POWER_CHANGE, pc, 6u);
    eng->ov.ufcs.msg_num = (uint8_t)((eng->ov.ufcs.msg_num + 1u) & 0x0Fu);
    if (flen == 0u) { return FASTCHG_ERR_OVERFLOW; }
    {
        uint16_t slew = (eng->limits && eng->limits->slew_mv_per_ms > 0u) ? eng->limits->slew_mv_per_ms : 15u;
        fastchg_err_t err = eng->hw->uart_tx(eng->hw->ctx, frame, flen);
        if (err == FASTCHG_OK && (eng->current_mv > max_mv || eng->current_ma > max_ma)) {
            uint32_t new_mv = (eng->current_mv > max_mv) ? max_mv : (uint32_t)eng->current_mv;
            uint32_t new_ma = (eng->current_ma > max_ma) ? max_ma : (uint32_t)eng->current_ma;
            if (eng->pwr && eng->pwr->set_vbus_target) {
                err = eng->pwr->set_vbus_target(eng->pwr->ctx, new_mv, new_ma, slew);
                if (err != FASTCHG_OK) { return err; }
            }
            eng->current_mv = (uint16_t)new_mv;
            eng->current_ma = (uint16_t)new_ma;
        }
        return err;
    }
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
    if (mv < 9000u) { return FASTCHG_ERR_INVALID_ARG; }
    if (eng->limits && eng->limits->sink_max_mv > 0u) {
        if (eng->limits->sink_max_mv < 9000u) { return FASTCHG_ERR_INVALID_ARG; }
        if (mv > eng->limits->sink_max_mv) { mv = eng->limits->sink_max_mv; }
    }
    err = dpdm_check_and_lock(eng, FASTCHG_PROTO_AFC);
    if (err != FASTCHG_OK) { return err; }
    eng->role = FASTCHG_ROLE_SINK;
    if (eng->mux && eng->mux->set_channel) { (void)eng->mux->set_channel(eng->mux->ctx, FASTCHG_MUX_CH0_MCU); }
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
    if (eng->limits && eng->limits->sink_max_mv > 0u && mv > eng->limits->sink_max_mv) { mv = eng->limits->sink_max_mv; }
    if (mv < 5000u) { return FASTCHG_ERR_INVALID_ARG; }
    if (mv > 25500u) { mv = 25500u; }
    err = dpdm_check_and_lock(eng, FASTCHG_PROTO_FCP);
    if (err != FASTCHG_OK) { return err; }
    eng->role = FASTCHG_ROLE_SINK;
    if (eng->mux && eng->mux->set_channel) { (void)eng->mux->set_channel(eng->mux->ctx, FASTCHG_MUX_CH0_MCU); }
    if (eng->hw->set_mode) { (void)eng->hw->set_mode(eng->hw->ctx, FASTCHG_DPDM_MODE_PULSE_1WIRE); }
    if (eng->hw->set_comp_thresh_mv) { (void)eng->hw->set_comp_thresh_mv(eng->hw->ctx, 1200u); }
    tx[0] = 0x0Cu; tx[1] = 0x2Cu; tx[2] = (uint8_t)(mv / 100u);
    tx[3] = fastchg_crc8_custom(0x07u, 0x00u, tx, 3u);
    err = eng->hw->onewire_xfer(eng->hw->ctx, tx, 4u, rx, (uint16_t)sizeof(rx), &rlen, AFC_FCP_UI_US);
    if (err != FASTCHG_OK || rlen == 0u || rx[0] != 0x08u) { dpdm_reset(eng); return (err != FASTCHG_OK) ? err : FASTCHG_ERR_REJECTED; }
    tx[0] = 0x0Cu; tx[1] = 0x2Bu; tx[2] = 0x01u;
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
    if (mv < 5000u) { return FASTCHG_ERR_INVALID_ARG; }
    if (eng->limits && eng->limits->sink_max_mv > 0u && mv > eng->limits->sink_max_mv) { mv = eng->limits->sink_max_mv; }
    if (mv < 5000u) { return FASTCHG_ERR_INVALID_ARG; }
    if (pe20 && mv > 21000u) { mv = 21000u; }
    if (eng->interlock) {
        fastchg_err_t err = fastchg_interlock_check_mtk_pe(eng->interlock);
        if (err != FASTCHG_OK) { return err; }
    }
    if (!pe20) {
        uint8_t cur_lvl = (eng->current_mv >= 12000u) ? 3u : (eng->current_mv >= 9000u) ? 2u : (eng->current_mv >= 7000u) ? 1u : 0u;
        uint8_t tgt_lvl = (mv >= 12000u) ? 3u : (mv >= 9000u) ? 2u : (mv >= 7000u) ? 1u : 0u;
        if (cur_lvl == tgt_lvl) {
            if (eng->interlock) { fastchg_interlock_clear(eng->interlock, FASTCHG_LOCK_VBUS_RAMP); }
            eng->active_proto = FASTCHG_PROTO_MTK_PE_1_1;
            eng->state = DPDM_STATE_MTK_PE_ACTIVE;
            return FASTCHG_OK;
        }
    }
    if (eng->interlock) {
        fastchg_interlock_set(eng->interlock, FASTCHG_LOCK_VBUS_RAMP);
    }
    memset(&eng->ov, 0, sizeof(eng->ov));
    eng->ov.mtk_pe.is_pe20 = pe20;
    eng->ov.mtk_pe.pulse_idx = 0u;
    if (!pe20) {
        uint8_t cur_lvl = (eng->current_mv >= 12000u) ? 3u : (eng->current_mv >= 9000u) ? 2u : (eng->current_mv >= 7000u) ? 1u : 0u;
        uint8_t tgt_lvl = (mv >= 12000u) ? 3u : (mv >= 9000u) ? 2u : (mv >= 7000u) ? 1u : 0u;
        uint8_t steps = (tgt_lvl > cur_lvl) ? (uint8_t)(tgt_lvl - cur_lvl) : (uint8_t)(cur_lvl - tgt_lvl);
        eng->ov.mtk_pe.step_down = (tgt_lvl < cur_lvl);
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
    fastchg_mux_channel_t ch = FASTCHG_MUX_CH0_MCU;
    bool sof = false;
    if (!eng || !eng->hw) { return FASTCHG_ERR_INVALID_ARG; }
    if (eng->mux && eng->mux->get_channel) { ch = eng->mux->get_channel(eng->mux->ctx); }
    if (eng->hw->usb_sof_detected) { sof = eng->hw->usb_sof_detected(eng->hw->ctx); }
    if (eng->interlock) {
        if (fastchg_interlock_has(eng->interlock, FASTCHG_LOCK_PD_ACTIVE | FASTCHG_LOCK_FAULT_OVP | FASTCHG_LOCK_USB_HUB) ||
            eng->interlock->arena_owner != FASTCHG_ARENA_NONE ||
            ch == FASTCHG_MUX_CH1_USB_HUB || sof) {
            return FASTCHG_ERR_INTERLOCK;
        }
    }
    dpdm_reset(eng);
    if (eng->interlock) {
        fastchg_interlock_set(eng->interlock, FASTCHG_LOCK_DPDM_BUS);
        eng->interlock->dpdm_owner_proto = adv_proto;
    }
    eng->role = FASTCHG_ROLE_SOURCE;
    eng->src_adv_proto = (uint8_t)adv_proto;
    eng->active_proto = (uint8_t)adv_proto;
    if (eng->mux && eng->mux->set_channel) { (void)eng->mux->set_channel(eng->mux->ctx, FASTCHG_MUX_CH0_MCU); }
    if (adv_proto == FASTCHG_PROTO_BC12_DCP || adv_proto == FASTCHG_PROTO_QC2_0 ||
        adv_proto == FASTCHG_PROTO_QC3_0 || adv_proto == FASTCHG_PROTO_QC3_PLUS) {
        uint16_t slew = (eng->limits && eng->limits->slew_mv_per_ms > 0u) ? eng->limits->slew_mv_per_ms : 15u;
        if (eng->hw->set_mode) { (void)eng->hw->set_mode(eng->hw->ctx, FASTCHG_DPDM_MODE_DAC_ADC); }
        if (eng->hw->set_dp_mv) { (void)eng->hw->set_dp_mv(eng->hw->ctx, 600); }
        if (eng->hw->set_dm_mv) { (void)eng->hw->set_dm_mv(eng->hw->ctx, 600); }
        {
            uint32_t smv = 5000u, sma = 3000u;
            dpdm_clamp_source_vi(eng, &smv, &sma);
            if (eng->pwr && eng->pwr->set_vbus_target) { (void)eng->pwr->set_vbus_target(eng->pwr->ctx, smv, sma, slew); }
            eng->current_mv = (uint16_t)smv; eng->current_ma = (uint16_t)sma;
        }
        eng->state = DPDM_STATE_SRC_BC12_DCP;
        eng->state_ts_ms = dpdm_now(eng);
#if FASTCHG_ENABLE_QC
        eng->ov.qc.qc_hold_start_ms = 0u; eng->ov.qc.dm_mirrored = false; eng->ov.qc.continuous = false;
#endif
        return FASTCHG_OK;
    }
    if (adv_proto == FASTCHG_PROTO_UFCS_1_0 || adv_proto == FASTCHG_PROTO_UFCS_2_0) {
#if FASTCHG_ENABLE_UFCS_SOURCE
        uint16_t slew = (eng->limits && eng->limits->slew_mv_per_ms > 0u) ? eng->limits->slew_mv_per_ms : 15u;
        uint32_t smv = 5000u, sma = 3000u;
        eng->ov.ufcs.ver = (adv_proto == FASTCHG_PROTO_UFCS_2_0) ? UFCS_VER_2_0 : UFCS_VER_1_0;
        eng->ov.ufcs.wdt_ms = 5000u;
        eng->ov.ufcs.wdt_ts_ms = dpdm_now(eng);
        if (eng->hw->set_mode) { (void)eng->hw->set_mode(eng->hw->ctx, FASTCHG_DPDM_MODE_UFCS_UART); }
        dpdm_clamp_source_vi(eng, &smv, &sma);
        if (eng->pwr && eng->pwr->set_vbus_target) { (void)eng->pwr->set_vbus_target(eng->pwr->ctx, smv, sma, slew); }
        eng->current_mv = (uint16_t)smv; eng->current_ma = (uint16_t)sma;
        eng->state = DPDM_STATE_SRC_UFCS_ACTIVE;
        return FASTCHG_OK;
#else
        dpdm_reset(eng);
        return FASTCHG_ERR_NO_SUPPORT;
#endif
    }
    {
        uint16_t slew = (eng->limits && eng->limits->slew_mv_per_ms > 0u) ? eng->limits->slew_mv_per_ms : 15u;
        uint32_t smv = 5000u, sma = 1500u;
        if (adv_proto == FASTCHG_PROTO_BC12_SDP) {
            if (eng->hw->set_mode) { (void)eng->hw->set_mode(eng->hw->ctx, FASTCHG_DPDM_MODE_HIZ); }
            sma = 500u;
        } else {
            if (eng->hw->set_mode) { (void)eng->hw->set_mode(eng->hw->ctx, FASTCHG_DPDM_MODE_DAC_ADC); }
            if (adv_proto == FASTCHG_PROTO_BC12_CDP) {
                if (eng->hw->set_dp_mv) { (void)eng->hw->set_dp_mv(eng->hw->ctx, -1); }
                if (eng->hw->set_dm_mv) { (void)eng->hw->set_dm_mv(eng->hw->ctx, 600); }
                sma = 1500u;
            } else if (adv_proto == FASTCHG_PROTO_APPLE_2P4A) {
                if (eng->hw->set_dp_mv) { (void)eng->hw->set_dp_mv(eng->hw->ctx, 2700); }
                if (eng->hw->set_dm_mv) { (void)eng->hw->set_dm_mv(eng->hw->ctx, 2700); }
                sma = 2400u;
            } else if (adv_proto == FASTCHG_PROTO_SAMSUNG_2A) {
                if (eng->hw->set_dp_mv) { (void)eng->hw->set_dp_mv(eng->hw->ctx, 1200); }
                if (eng->hw->set_dm_mv) { (void)eng->hw->set_dm_mv(eng->hw->ctx, 1200); }
                sma = 2000u;
            } else {
                if (eng->hw->set_dp_mv) { (void)eng->hw->set_dp_mv(eng->hw->ctx, 600); }
                if (eng->hw->set_dm_mv) { (void)eng->hw->set_dm_mv(eng->hw->ctx, 600); }
                sma = 1500u;
            }
        }
        dpdm_clamp_source_vi(eng, &smv, &sma);
        if (eng->pwr && eng->pwr->set_vbus_target) { (void)eng->pwr->set_vbus_target(eng->pwr->ctx, smv, sma, slew); }
        eng->current_mv = (uint16_t)smv; eng->current_ma = (uint16_t)sma;
    }
    eng->state = DPDM_STATE_SRC_LEGACY_ADV;
    return FASTCHG_OK;
#endif
}

void dpdm_tick(dpdm_engine_t *eng, uint32_t now_ms) {
    uint32_t dp_mv = 0u, dm_mv = 0u;
    (void)now_ms;
    if (!eng) { return; }
#if FASTCHG_ENABLE_MTK_PE
    if (eng->state == DPDM_STATE_MTK_PE_PULSING) {
        if (!eng->pwr || !eng->pwr->pulse_load) { dpdm_reset(eng); return; }
        if (eng->interlock && fastchg_interlock_has(eng->interlock, FASTCHG_LOCK_FAULT_OVP | FASTCHG_LOCK_PD_ACTIVE | FASTCHG_LOCK_SOURCE)) {
            dpdm_reset(eng); return;
        }
        if ((int32_t)(now_ms - eng->ov.mtk_pe.next_pulse_ms) >= 0) {
            static const uint16_t pe11_up_pat[6]   = { 100u, 100u, 300u, 300u, 300u, 500u };
            static const uint16_t pe11_down_pat[6] = { 300u, 300u, 300u, 100u, 100u, 500u };
            uint16_t dur;
            if (!eng->ov.mtk_pe.is_pe20) {
                dur = eng->ov.mtk_pe.step_down ? pe11_down_pat[eng->ov.mtk_pe.pulse_idx % 6u]
                                               : pe11_up_pat[eng->ov.mtk_pe.pulse_idx % 6u];
                (void)eng->pwr->pulse_load(eng->pwr->ctx, 350u, dur);
            } else {
                uint8_t bit = (uint8_t)((eng->ov.mtk_pe.pe20_code >> (4u - eng->ov.mtk_pe.pulse_idx)) & 1u);
                dur = bit ? 100u : 50u;
                (void)eng->pwr->pulse_load(eng->pwr->ctx, 400u, dur);
            }
            eng->ov.mtk_pe.pulse_idx++;
            eng->ov.mtk_pe.next_pulse_ms = now_ms + dur + 10u;
            if (eng->ov.mtk_pe.pulse_idx >= eng->ov.mtk_pe.pulse_total) {
                eng->current_mv = eng->target_mv;
                eng->state = DPDM_STATE_MTK_PE_ACTIVE;
                if (eng->interlock) { fastchg_interlock_clear(eng->interlock, FASTCHG_LOCK_VBUS_RAMP); }
            }
        }
        return;
    }
#endif
    if (!eng->hw) { return; }

    switch (eng->state) {
#if FASTCHG_ENABLE_BC12_LEGACY
        case DPDM_STATE_BC12_PRI_WAIT:
            if ((now_ms - eng->state_ts_ms) >= BC12_PRI_WAIT_MS) {
                if (eng->hw->read_dpdm_mv) { (void)eng->hw->read_dpdm_mv(eng->hw->ctx, &dp_mv, &dm_mv); }
                if (dm_mv < 300u) {
                    if (eng->interlock) { fastchg_interlock_clear(eng->interlock, FASTCHG_LOCK_DPDM_BUS); eng->interlock->dpdm_owner_proto = FASTCHG_PROTO_NONE; }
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
                if (eng->interlock) { fastchg_interlock_clear(eng->interlock, FASTCHG_LOCK_DPDM_BUS); eng->interlock->dpdm_owner_proto = FASTCHG_PROTO_NONE; }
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
            if (eng->interlock && fastchg_interlock_has(eng->interlock, FASTCHG_LOCK_FAULT_OVP | FASTCHG_LOCK_PD_ACTIVE | FASTCHG_LOCK_SOURCE)) {
                dpdm_reset(eng); break;
            }
            if ((now_ms - eng->state_ts_ms) >= QC_HOLD_WAIT_MS) {
                if (eng->hw->read_dpdm_mv) { (void)eng->hw->read_dpdm_mv(eng->hw->ctx, &dp_mv, &dm_mv); }
                if (dm_mv < 300u) { eng->state = DPDM_STATE_QC_READY; eng->active_proto = FASTCHG_PROTO_QC2_0; eng->current_mv = 5000u; }
                else { dpdm_reset(eng); }
            }
            break;
        case DPDM_STATE_QC_READY:
            if (eng->interlock && fastchg_interlock_has(eng->interlock, FASTCHG_LOCK_FAULT_OVP | FASTCHG_LOCK_PD_ACTIVE | FASTCHG_LOCK_SOURCE)) {
                dpdm_reset(eng); break;
            }
            if (eng->ov.qc.continuous && eng->ov.qc.pulses_pending != 0 && (now_ms - eng->ov.qc.last_pulse_ms) >= QC_PULSE_GAP_MS) {
                uint16_t step = eng->ov.qc.is_qc3_plus ? 20u : 200u;
                bool inc = (eng->ov.qc.pulses_pending > 0);
                if (!eng->hw->qc_pulse || eng->hw->qc_pulse(eng->hw->ctx, inc, 1000u) == FASTCHG_OK) {
                    if (inc) { eng->ov.qc.pulses_pending--; eng->current_mv = (uint16_t)(eng->current_mv + step); }
                    else { eng->ov.qc.pulses_pending++; if (eng->current_mv > step) { eng->current_mv = (uint16_t)(eng->current_mv - step); } }
                    eng->ov.qc.last_pulse_ms = now_ms;
                }
            }
            break;
#endif
#if FASTCHG_ENABLE_UFCS
#if FASTCHG_ENABLE_UFCS_SOURCE
        case DPDM_STATE_SRC_UFCS_ACTIVE:
            if (eng->interlock && fastchg_interlock_has(eng->interlock, FASTCHG_LOCK_FAULT_OVP | FASTCHG_LOCK_PD_ACTIVE)) {
                dpdm_reset(eng); break;
            }
            if (eng->ov.ufcs.wdt_ms > 0u && (now_ms - eng->ov.ufcs.wdt_ts_ms) >= eng->ov.ufcs.wdt_ms) {
                uint32_t smv = 5000u, sma = 500u;
                uint16_t slew = (eng->limits && eng->limits->slew_mv_per_ms > 0u) ? eng->limits->slew_mv_per_ms : 15u;
                dpdm_clamp_source_vi(eng, &smv, &sma);
                if (eng->pwr && eng->pwr->set_vbus_target) {
                    (void)eng->pwr->set_vbus_target(eng->pwr->ctx, smv, sma, slew);
                }
                dpdm_reset(eng);
            }
            break;
#endif
        case DPDM_STATE_UFCS_ACTIVE:
            if (eng->interlock && fastchg_interlock_has(eng->interlock, FASTCHG_LOCK_FAULT_OVP | FASTCHG_LOCK_PD_ACTIVE | FASTCHG_LOCK_SOURCE | FASTCHG_LOCK_USB_HUB)) {
                dpdm_reset(eng); break;
            }
            if ((now_ms - eng->ov.ufcs.wdt_ts_ms) >= (uint32_t)(eng->ov.ufcs.wdt_ms / 2u)) {
                uint8_t rx[32]; uint16_t rlen = 0u;
                uint8_t raddr, rmnum, rver, rmtype, rcmd;
                const uint8_t *rpl = NULL; uint8_t rplen = 0u;
                eng->ov.ufcs.wdt_ts_ms = now_ms;
                if (ufcs_tx_rx(eng, UFCS_MTYPE_CTRL, UFCS_CTRL_GET_SRC_INFO, NULL, 0u, rx, (uint16_t)sizeof(rx), &rlen) != FASTCHG_OK ||
                    dpdm_ufcs_decode_frame(rx, rlen, &raddr, &rmnum, &rver, &rmtype, &rcmd, &rpl, &rplen) != FASTCHG_OK) {
                    if (++eng->ov.ufcs.hb_fail_cnt >= 3u) {
                        dpdm_reset(eng);
                    }
                } else {
                    eng->ov.ufcs.hb_fail_cnt = 0u;
                }
            }
            break;
#endif
#if FASTCHG_ENABLE_DPDM_SOURCE
        case DPDM_STATE_SRC_LEGACY_ADV:
            if (eng->interlock && fastchg_interlock_has(eng->interlock, FASTCHG_LOCK_PD_ACTIVE | FASTCHG_LOCK_FAULT_OVP)) {
                dpdm_reset(eng); break;
            }
            if (eng->hw->read_dpdm_mv && eng->pwr && eng->pwr->set_vbus_target) {
                uint16_t slew = (eng->limits && eng->limits->slew_mv_per_ms > 0u) ? eng->limits->slew_mv_per_ms : 15u;
                uint32_t tgt_mv = 0u, tgt_ma = 0u;
                (void)eng->hw->read_dpdm_mv(eng->hw->ctx, &dp_mv, &dm_mv);
                if (dp_mv > 2500u && dm_mv >= 400u && dm_mv <= 1000u && eng->current_mv != 9000u &&
                    (eng->src_adv_proto == FASTCHG_PROTO_QC2_0 || eng->src_adv_proto == FASTCHG_PROTO_QC3_0 ||
                     eng->src_adv_proto == FASTCHG_PROTO_QC3_PLUS)) {
                    tgt_mv = 9000u; tgt_ma = 2000u;
                } else if (dp_mv >= 400u && dp_mv <= 1000u && dm_mv >= 400u && dm_mv <= 1000u &&
                           eng->current_mv != 12000u && eng->src_adv_proto == FASTCHG_PROTO_QC2_0) {
                    tgt_mv = 12000u; tgt_ma = 1500u;
                }
                if (tgt_mv > 0u) {
                    uint32_t req_mv = tgt_mv;
                    dpdm_clamp_source_vi(eng, &tgt_mv, &tgt_ma);
                    if (tgt_mv == req_mv && tgt_ma > 0u &&
                        eng->pwr->set_vbus_target(eng->pwr->ctx, tgt_mv, tgt_ma, slew) == FASTCHG_OK) {
                        eng->current_mv = (uint16_t)tgt_mv;
                        eng->current_ma = (uint16_t)tgt_ma;
                    }
                }
            }
            break;
        case DPDM_STATE_SRC_BC12_DCP:
            if (eng->interlock && fastchg_interlock_has(eng->interlock, FASTCHG_LOCK_PD_ACTIVE | FASTCHG_LOCK_FAULT_OVP)) {
                dpdm_reset(eng); break;
            }
            if (eng->hw->read_dpdm_mv) {
                dp_mv = 0u; dm_mv = 0u;
                (void)eng->hw->read_dpdm_mv(eng->hw->ctx, &dp_mv, &dm_mv);
                if (dp_mv >= 400u && dp_mv <= 800u) {
#if FASTCHG_ENABLE_QC
                    bool allow_qc = (eng->src_adv_proto == FASTCHG_PROTO_QC2_0 ||
                                     eng->src_adv_proto == FASTCHG_PROTO_QC3_0 ||
                                     eng->src_adv_proto == FASTCHG_PROTO_QC3_PLUS);
                    if (!eng->ov.qc.dm_mirrored) {
                        if (eng->hw->set_dm_mv) { (void)eng->hw->set_dm_mv(eng->hw->ctx, 600); }
                        eng->ov.qc.dm_mirrored = true;
                        eng->ov.qc.qc_hold_start_ms = now_ms;
                        eng->active_proto = FASTCHG_PROTO_BC12_DCP;
                    } else if (allow_qc && (now_ms - eng->ov.qc.qc_hold_start_ms) >= 1250u) {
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
            if (eng->interlock && fastchg_interlock_has(eng->interlock, FASTCHG_LOCK_PD_ACTIVE | FASTCHG_LOCK_FAULT_OVP)) {
                dpdm_reset(eng); break;
            }
            if (eng->hw->read_dpdm_mv) {
                uint32_t tgt_mv = 0u;
                dp_mv = 0u; dm_mv = 0u;
                (void)eng->hw->read_dpdm_mv(eng->hw->ctx, &dp_mv, &dm_mv);
                if (dp_mv >= 400u && dp_mv <= 800u && dm_mv >= 2700u &&
                    (eng->src_adv_proto == FASTCHG_PROTO_QC3_0 || eng->src_adv_proto == FASTCHG_PROTO_QC3_PLUS)) {
                    eng->ov.qc.continuous = true;
                    eng->active_proto = eng->src_adv_proto;
                } else {
                    eng->ov.qc.continuous = false;
                    if (dp_mv >= 2700u && dm_mv >= 400u && dm_mv <= 800u) { tgt_mv = 9000u; }
                    else if (dp_mv >= 400u && dp_mv <= 800u && dm_mv >= 400u && dm_mv <= 800u) { tgt_mv = 12000u; }
                    else if (dp_mv >= 2700u && dm_mv >= 2700u) { tgt_mv = 20000u; }
                    else if (dp_mv >= 400u && dp_mv <= 800u && dm_mv < 300u) { tgt_mv = 5000u; }
                    if (tgt_mv > 0u) {
                        uint32_t req_mv = tgt_mv;
                        uint32_t tgt_ma = 3000u;
                        dpdm_clamp_source_vi(eng, &tgt_mv, &tgt_ma);
                        if (tgt_mv == req_mv && tgt_ma > 0u && tgt_mv != eng->current_mv) {
                            uint16_t slew = (eng->limits && eng->limits->slew_mv_per_ms > 0u) ? eng->limits->slew_mv_per_ms : 15u;
                            if (!eng->pwr || !eng->pwr->set_vbus_target ||
                                eng->pwr->set_vbus_target(eng->pwr->ctx, tgt_mv, tgt_ma, slew) == FASTCHG_OK) {
                                eng->current_mv = (uint16_t)tgt_mv;
                                eng->current_ma = (uint16_t)tgt_ma;
                                eng->active_proto = FASTCHG_PROTO_QC2_0;
                            }
                        }
                    }
                }
            }
            break;
#endif
#endif /* FASTCHG_ENABLE_DPDM_SOURCE */
        case DPDM_STATE_AFC_ACTIVE:
        case DPDM_STATE_FCP_ACTIVE:
        case DPDM_STATE_MTK_PE_ACTIVE:
            if (eng->interlock && fastchg_interlock_has(eng->interlock, FASTCHG_LOCK_FAULT_OVP | FASTCHG_LOCK_PD_ACTIVE | FASTCHG_LOCK_SOURCE)) {
                dpdm_reset(eng);
            }
            break;
        default: break;
    }
}

#else
typedef int fastchg_dpdm_disabled_t;
#endif
