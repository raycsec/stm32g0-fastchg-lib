#include <string.h>
#include "fastchg/vendor.h"
#include "fastchg/crc.h"

#if FASTCHG_ENABLE_VIVO

#define VIVO_CMD_IDENTIFY   0x10u
#define VIVO_CMD_CHALLENGE  0x11u
#define VIVO_CMD_VERIFY     0x12u
#define VIVO_CMD_SET_VI     0x13u
#define VIVO_CMD_KEEPALIVE  0x14u
#define VIVO_UI_US          120u
#define VIVO_HB_MS          1500u

void vendor_vivo_init(vendor_vivo_ctx_t *ctx, const fastchg_dpdm_hal_t *hw,
                      const fastchg_vendor_keys_t *keys) {
    if (!ctx) { return; }
    memset(ctx, 0, sizeof(*ctx));
    ctx->hw = hw;
    ctx->keys = keys;
    ctx->state = VIVO_STATE_IDLE;
}

fastchg_err_t vendor_vivo_handshake(vendor_vivo_ctx_t *ctx, uint32_t now_ms) {
    uint8_t tx[10], rx[12], sig[4];
    uint16_t rlen = 0u;
    fastchg_err_t err;

    if (!ctx || !ctx->hw || !ctx->hw->onewire_xfer || !ctx->keys) { return FASTCHG_ERR_INVALID_ARG; }
    if (!ctx->keys->vivo_key_loaded) { return FASTCHG_ERR_KEY_NOT_SET; }
    if (ctx->hw->set_mode) { (void)ctx->hw->set_mode(ctx->hw->ctx, FASTCHG_DPDM_MODE_PULSE_1WIRE); }

    ctx->authenticated = false;
    ctx->state = VIVO_STATE_IDENTIFY;
    tx[0] = VIVO_CMD_IDENTIFY;
    tx[1] = fastchg_crc8_custom(0x29u, 0x00u, tx, 1u);
    err = ctx->hw->onewire_xfer(ctx->hw->ctx, tx, 2u, rx, (uint16_t)sizeof(rx), &rlen, VIVO_UI_US);
    if (err != FASTCHG_OK || rlen < 4u) { ctx->state = VIVO_STATE_ERROR; return (err != FASTCHG_OK) ? err : FASTCHG_ERR_TIMEOUT; }
    ctx->adapter_ver = (uint16_t)(((uint16_t)rx[0] << 8) | rx[1]);
    ctx->max_mv = ((uint32_t)rx[2] * 1000u > 22000u) ? 22000u : (uint16_t)((uint32_t)rx[2] * 1000u);
    ctx->max_ma = (uint16_t)((uint16_t)rx[3] * 100u);

    ctx->state = VIVO_STATE_AUTH;
    tx[0] = VIVO_CMD_CHALLENGE;
    tx[1] = fastchg_crc8_custom(0x29u, 0x00u, tx, 1u);
    err = ctx->hw->onewire_xfer(ctx->hw->ctx, tx, 2u, rx, (uint16_t)sizeof(rx), &rlen, VIVO_UI_US);
    if (err != FASTCHG_OK || rlen < 4u) { ctx->state = VIVO_STATE_ERROR; return (err != FASTCHG_OK) ? err : FASTCHG_ERR_TIMEOUT; }
    err = ctx->keys->vivo_sign_cb
              ? ctx->keys->vivo_sign_cb(ctx->keys->vivo_key, rx, 4u, sig, 4u, ctx->keys->crypto_user_ctx)
              : fastchg_vendor_default_mac(ctx->keys->vivo_key, rx, 4u, sig, 4u);
    if (err != FASTCHG_OK) {
        volatile uint8_t *vp = sig; uint8_t k;
        for (k = 0; k < 4u; ++k) { vp[k] = 0u; }
        vp = rx; for (k = 0; k < sizeof(rx); ++k) { vp[k] = 0u; }
        ctx->state = VIVO_STATE_ERROR; return err;
    }
    tx[0] = VIVO_CMD_VERIFY;
    memcpy(&tx[1], sig, 4u);
    tx[5] = fastchg_crc8_custom(0x29u, 0x00u, tx, 5u);
    err = ctx->hw->onewire_xfer(ctx->hw->ctx, tx, 6u, rx, (uint16_t)sizeof(rx), &rlen, VIVO_UI_US);
    { volatile uint8_t *vp = sig; uint8_t k; for (k = 0; k < 4u; ++k) { vp[k] = 0u; } vp = tx; for (k = 0; k < sizeof(tx); ++k) { vp[k] = 0u; } }
    if (err != FASTCHG_OK || rlen < 1u || rx[0] != 0x01u) { ctx->state = VIVO_STATE_ERROR; return FASTCHG_ERR_AUTH_FAIL; }

    ctx->authenticated = true;
    ctx->wdt_fail_cnt = 0u;
    ctx->state = VIVO_STATE_READY;
    ctx->hb_ts_ms = now_ms;
    return FASTCHG_OK;
}

fastchg_err_t vendor_vivo_set_vi(vendor_vivo_ctx_t *ctx, uint32_t mv, uint32_t ma) {
    uint8_t tx[6], rx[4];
    uint16_t rlen = 0u;
    fastchg_err_t err;
    if (!ctx || !ctx->hw || !ctx->hw->onewire_xfer || !ctx->keys) { return FASTCHG_ERR_INVALID_ARG; }
    if (!ctx->keys->vivo_key_loaded) { return FASTCHG_ERR_KEY_NOT_SET; }
    if (!ctx->authenticated || ctx->state != VIVO_STATE_READY) { return FASTCHG_ERR_NOT_READY; }
    if (mv == 0u || ma == 0u) { return FASTCHG_ERR_INVALID_ARG; }
    if (ctx->max_mv > 0u && mv > ctx->max_mv) { mv = ctx->max_mv; }
    if (ctx->max_ma > 0u && ma > ctx->max_ma) { ma = ctx->max_ma; }
    if (mv > 25500u) { mv = 25500u; }
    if (ma > 12750u) { ma = 12750u; }
    tx[0] = VIVO_CMD_SET_VI;
    tx[1] = (uint8_t)((mv / 20u) >> 8);
    tx[2] = (uint8_t)((mv / 20u) & 0xFFu);
    tx[3] = (uint8_t)(ma / 50u);
    tx[4] = fastchg_crc8_custom(0x29u, 0x00u, tx, 4u);
    err = ctx->hw->onewire_xfer(ctx->hw->ctx, tx, 5u, rx, (uint16_t)sizeof(rx), &rlen, VIVO_UI_US);
    if (err != FASTCHG_OK || rlen < 1u || rx[0] != 0x01u) { return (err != FASTCHG_OK) ? err : FASTCHG_ERR_REJECTED; }
    ctx->req_mv = (uint16_t)mv;
    ctx->req_ma = (uint16_t)ma;
    return FASTCHG_OK;
}

void vendor_vivo_tick(vendor_vivo_ctx_t *ctx, uint32_t now_ms) {
    uint8_t tx[2], rx[2];
    uint16_t rlen = 0u;
    if (!ctx || !ctx->hw || !ctx->hw->onewire_xfer || ctx->state != VIVO_STATE_READY) { return; }
    if ((now_ms - ctx->hb_ts_ms) >= VIVO_HB_MS) {
        ctx->hb_ts_ms = now_ms;
        tx[0] = VIVO_CMD_KEEPALIVE;
        tx[1] = fastchg_crc8_custom(0x29u, 0x00u, tx, 1u);
        if (ctx->hw->onewire_xfer(ctx->hw->ctx, tx, 2u, rx, (uint16_t)sizeof(rx), &rlen, VIVO_UI_US) != FASTCHG_OK || rlen < 1u || rx[0] != 0x01u) {
            if (++ctx->wdt_fail_cnt >= 3u) { ctx->authenticated = false; ctx->state = VIVO_STATE_ERROR; }
        } else {
            ctx->wdt_fail_cnt = 0u;
        }
    }
}

#else
typedef int fastchg_vendor_vivo_disabled_t;
#endif
