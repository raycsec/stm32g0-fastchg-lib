#include <string.h>
#include "fastchg/vendor.h"
#include "fastchg/crc.h"

#if FASTCHG_ENABLE_SCP

#define SCP_CMD_SBRRD       0x0Bu
#define SCP_CMD_SBRWR       0x0Cu
#define SCP_REG_CLASS       0x80u
#define SCP_REG_MAX_V       0x81u
#define SCP_REG_MAX_I       0x82u
#define SCP_REG_CABLE_R     0x83u
#define SCP_REG_TEMP        0x84u
#define SCP_REG_AUTH_CHAL   0xA0u
#define SCP_REG_AUTH_RESP   0xA1u
#define SCP_REG_SET_V       0xB0u
#define SCP_REG_SET_I       0xB1u
#define SCP_REG_CTRL        0xB2u
#define SCP_UI_US           160u
#define SCP_WDT_MS          1000u

static fastchg_err_t scp_read_reg(const vendor_scp_ctx_t *ctx, uint8_t reg, uint8_t *val) {
    uint8_t tx[3], rx[4];
    uint16_t rlen = 0u;
    fastchg_err_t err;
    tx[0] = SCP_CMD_SBRRD; tx[1] = reg;
    tx[2] = fastchg_crc8_custom(0x07u, 0x00u, tx, 2u);
    err = ctx->hw->onewire_xfer(ctx->hw->ctx, tx, 3u, rx, (uint16_t)sizeof(rx), &rlen, SCP_UI_US);
    if (err != FASTCHG_OK || rlen < 2u || rx[0] != 0x08u) { return (err != FASTCHG_OK) ? err : FASTCHG_ERR_PROTOCOL; }
    *val = rx[1];
    return FASTCHG_OK;
}

static fastchg_err_t scp_write_reg(const vendor_scp_ctx_t *ctx, uint8_t reg, uint8_t val) {
    uint8_t tx[4], rx[4];
    uint16_t rlen = 0u;
    fastchg_err_t err;
    tx[0] = SCP_CMD_SBRWR; tx[1] = reg; tx[2] = val;
    tx[3] = fastchg_crc8_custom(0x07u, 0x00u, tx, 3u);
    err = ctx->hw->onewire_xfer(ctx->hw->ctx, tx, 4u, rx, (uint16_t)sizeof(rx), &rlen, SCP_UI_US);
    if (err != FASTCHG_OK || rlen < 1u || rx[0] != 0x08u) { return (err != FASTCHG_OK) ? err : FASTCHG_ERR_REJECTED; }
    return FASTCHG_OK;
}

void vendor_scp_init(vendor_scp_ctx_t *ctx, const fastchg_dpdm_hal_t *hw,
                     const fastchg_vendor_keys_t *keys) {
    if (!ctx) { return; }
    memset(ctx, 0, sizeof(*ctx));
    ctx->hw = hw;
    ctx->keys = keys;
    ctx->state = SCP_STATE_IDLE;
}

fastchg_err_t vendor_scp_handshake(vendor_scp_ctx_t *ctx, uint32_t now_ms) {
    uint8_t v = 0u, chal = 0u, sig = 0u;
    fastchg_err_t err;

    if (!ctx || !ctx->hw || !ctx->hw->onewire_xfer || !ctx->keys) { return FASTCHG_ERR_INVALID_ARG; }
    if (!ctx->keys->huawei_scp_key_loaded) { return FASTCHG_ERR_KEY_NOT_SET; }
    if (ctx->hw->set_mode) { (void)ctx->hw->set_mode(ctx->hw->ctx, FASTCHG_DPDM_MODE_PULSE_1WIRE); }

    ctx->authenticated = false;
    ctx->state = SCP_STATE_PROBE;
    if ((err = scp_read_reg(ctx, SCP_REG_CLASS, &ctx->adapter_class)) != FASTCHG_OK) { ctx->state = SCP_STATE_ERROR; return err; }
    if (scp_read_reg(ctx, SCP_REG_MAX_V, &v) == FASTCHG_OK) {
        ctx->max_mv = (uint16_t)((uint16_t)v * 100u);
#if !FASTCHG_ENABLE_SCP_HV
        if (ctx->max_mv > 5000u) { ctx->max_mv = 5000u; }
#endif
    }
    if (scp_read_reg(ctx, SCP_REG_MAX_I, &v) == FASTCHG_OK) { ctx->max_ma = (uint16_t)((uint16_t)v * 50u); }
    if (scp_read_reg(ctx, SCP_REG_CABLE_R, &v) == FASTCHG_OK) { ctx->cable_mohm = (uint16_t)((uint16_t)v * 5u); }
    if (scp_read_reg(ctx, SCP_REG_TEMP, &v) == FASTCHG_OK) { ctx->adapter_temp_c = (int16_t)(int8_t)v; }

    ctx->state = SCP_STATE_AUTH;
    if ((err = scp_read_reg(ctx, SCP_REG_AUTH_CHAL, &chal)) != FASTCHG_OK) { ctx->state = SCP_STATE_ERROR; return err; }
    err = ctx->keys->huawei_scp_sign_cb
              ? ctx->keys->huawei_scp_sign_cb(ctx->keys->huawei_scp_key, &chal, 1u, &sig, 1u, ctx->keys->crypto_user_ctx)
              : fastchg_vendor_default_mac(ctx->keys->huawei_scp_key, &chal, 1u, &sig, 1u);
    if (err != FASTCHG_OK) {
        volatile uint8_t *vp = &chal; *vp = 0u; vp = &sig; *vp = 0u;
        ctx->state = SCP_STATE_ERROR; return err;
    }
    err = scp_write_reg(ctx, SCP_REG_AUTH_RESP, sig);
    { volatile uint8_t *vp = &chal; *vp = 0u; vp = &sig; *vp = 0u; }
    if (err != FASTCHG_OK) { ctx->state = SCP_STATE_ERROR; return FASTCHG_ERR_AUTH_FAIL; }

    ctx->authenticated = true;
    ctx->wdt_fail_cnt = 0u;
    ctx->state = SCP_STATE_READY;
    ctx->wdt_ts_ms = now_ms;
    return FASTCHG_OK;
}

fastchg_err_t vendor_scp_set_vi(vendor_scp_ctx_t *ctx, uint32_t mv, uint32_t ma) {
    fastchg_err_t err;
    if (!ctx || !ctx->hw || !ctx->hw->onewire_xfer || !ctx->keys) { return FASTCHG_ERR_INVALID_ARG; }
    if (!ctx->keys->huawei_scp_key_loaded) { return FASTCHG_ERR_KEY_NOT_SET; }
    if (!ctx->authenticated || ctx->state != SCP_STATE_READY) { return FASTCHG_ERR_NOT_READY; }
    if (mv == 0u || ma == 0u) { return FASTCHG_ERR_INVALID_ARG; }
    if (ctx->max_mv > 0u && mv > ctx->max_mv) { mv = ctx->max_mv; }
    if (ctx->max_ma > 0u && ma > ctx->max_ma) { ma = ctx->max_ma; }
#if !FASTCHG_ENABLE_SCP_HV
    if (mv > 5000u) { mv = 5000u; }
#endif
    if (mv > 25500u) { mv = 25500u; }
    if (ma > 12750u) { ma = 12750u; }
    if ((err = scp_write_reg(ctx, SCP_REG_SET_V, (uint8_t)(mv / 100u))) != FASTCHG_OK) { return err; }
    if ((err = scp_write_reg(ctx, SCP_REG_SET_I, (uint8_t)(ma / 50u))) != FASTCHG_OK) { return err; }
    if ((err = scp_write_reg(ctx, SCP_REG_CTRL, 0x01u)) != FASTCHG_OK) { return err; }
    ctx->req_mv = (uint16_t)mv;
    ctx->req_ma = (uint16_t)ma;
    return FASTCHG_OK;
}

void vendor_scp_tick(vendor_scp_ctx_t *ctx, uint32_t now_ms) {
    uint8_t t = 0u;
    if (!ctx || !ctx->hw || !ctx->hw->onewire_xfer || ctx->state != SCP_STATE_READY) { return; }
    if ((now_ms - ctx->wdt_ts_ms) >= SCP_WDT_MS) {
        ctx->wdt_ts_ms = now_ms;
        if (scp_read_reg(ctx, SCP_REG_TEMP, &t) == FASTCHG_OK) {
            ctx->adapter_temp_c = (int16_t)(int8_t)t;
            ctx->wdt_fail_cnt = 0u;
        } else if (++ctx->wdt_fail_cnt >= 3u) {
            ctx->authenticated = false;
            ctx->state = SCP_STATE_ERROR;
        }
    }
}

#else
typedef int fastchg_vendor_scp_disabled_t;
#endif
