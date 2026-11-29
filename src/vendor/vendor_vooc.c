#include <string.h>
#include "fastchg/vendor.h"

#if FASTCHG_ENABLE_VOOC

#define VOOC_CMD_SYNC        0x1A5u
#define VOOC_CMD_ADAPTER_ID  0x1A6u
#define VOOC_CMD_AUTH_REQ    0x1A7u
#define VOOC_CMD_AUTH_RESP   0x1A8u
#define VOOC_CMD_SET_VI      0x1A9u
#define VOOC_CMD_WATCHDOG    0x1AAu
#define VOOC_WDT_MS          1000u

void vendor_vooc_init(vendor_vooc_ctx_t *ctx, const fastchg_dpdm_hal_t *hw,
                      const fastchg_vendor_keys_t *keys) {
    if (!ctx) { return; }
    memset(ctx, 0, sizeof(*ctx));
    ctx->hw = hw;
    ctx->keys = keys;
    ctx->state = VOOC_STATE_IDLE;
}

fastchg_err_t vendor_vooc_handshake(vendor_vooc_ctx_t *ctx, uint32_t now_ms) {
    uint16_t rx = 0u, nonce_w = 0u, sig_w;
    uint8_t chal[2], sig[2];
    fastchg_err_t err;

    if (!ctx || !ctx->hw || !ctx->hw->vooc_xfer_word || !ctx->keys) { return FASTCHG_ERR_INVALID_ARG; }
    if (!ctx->keys->vooc_key_loaded) { return FASTCHG_ERR_KEY_NOT_SET; }
    if (ctx->hw->set_mode) { (void)ctx->hw->set_mode(ctx->hw->ctx, FASTCHG_DPDM_MODE_VOOC_SYNC); }

    ctx->authenticated = false;
    ctx->state = VOOC_STATE_SYNC;
    err = ctx->hw->vooc_xfer_word(ctx->hw->ctx, VOOC_CMD_SYNC, 10u, &rx);
    if (err != FASTCHG_OK || rx == 0u) { ctx->state = VOOC_STATE_ERROR; return (err != FASTCHG_OK) ? err : FASTCHG_ERR_TIMEOUT; }

    ctx->state = VOOC_STATE_ADAPTER_ID;
    err = ctx->hw->vooc_xfer_word(ctx->hw->ctx, VOOC_CMD_ADAPTER_ID, 10u, &rx);
    if (err != FASTCHG_OK) { ctx->state = VOOC_STATE_ERROR; return err; }
    ctx->adapter_id = (uint8_t)(rx & 0xFFu);
#if FASTCHG_ENABLE_VOOC_SUPERVOOC
    ctx->is_supervooc = (ctx->adapter_id >= 0x30u);
#else
    ctx->is_supervooc = false;
#endif
    ctx->max_mv = ctx->is_supervooc ? 11000u : 5000u;
    ctx->max_ma = ctx->is_supervooc ? 6000u : 4000u;

    ctx->state = VOOC_STATE_AUTH;
    err = ctx->hw->vooc_xfer_word(ctx->hw->ctx, VOOC_CMD_AUTH_REQ, 10u, &nonce_w);
    if (err != FASTCHG_OK) { ctx->state = VOOC_STATE_ERROR; return err; }
    chal[0] = (uint8_t)(nonce_w & 0xFFu);
    chal[1] = (uint8_t)(nonce_w >> 8);
    err = ctx->keys->vooc_sign_cb
              ? ctx->keys->vooc_sign_cb(ctx->keys->vooc_key, chal, 2u, sig, 2u, ctx->keys->crypto_user_ctx)
              : fastchg_vendor_default_mac(ctx->keys->vooc_key, chal, 2u, sig, 2u);
    if (err != FASTCHG_OK) {
        volatile uint8_t *vp = chal; vp[0] = 0u; vp[1] = 0u; vp = sig; vp[0] = 0u; vp[1] = 0u;
        ctx->state = VOOC_STATE_ERROR; return err;
    }
    sig_w = (uint16_t)(((uint16_t)sig[1] << 8) | sig[0]);
    { volatile uint8_t *vp = chal; vp[0] = 0u; vp[1] = 0u; vp = sig; vp[0] = 0u; vp[1] = 0u; }
    err = ctx->hw->vooc_xfer_word(ctx->hw->ctx, (uint16_t)(VOOC_CMD_AUTH_RESP ^ (sig_w & 0x03FFu)), 10u, &rx);
    if (err != FASTCHG_OK || rx != 0x0001u) { ctx->state = VOOC_STATE_ERROR; return FASTCHG_ERR_AUTH_FAIL; }

    ctx->authenticated = true;
    ctx->wdt_fail_cnt = 0u;
    ctx->state = VOOC_STATE_READY;
    ctx->wdt_ts_ms = now_ms;
    return FASTCHG_OK;
}

fastchg_err_t vendor_vooc_set_vi(vendor_vooc_ctx_t *ctx, uint32_t mv, uint32_t ma) {
    uint16_t rx = 0u, vcode;
    fastchg_err_t err;
    if (!ctx || !ctx->hw || !ctx->hw->vooc_xfer_word || !ctx->keys) { return FASTCHG_ERR_INVALID_ARG; }
    if (!ctx->keys->vooc_key_loaded) { return FASTCHG_ERR_KEY_NOT_SET; }
    if (!ctx->authenticated || ctx->state != VOOC_STATE_READY) { return FASTCHG_ERR_NOT_READY; }
    if (mv == 0u || ma == 0u) { return FASTCHG_ERR_INVALID_ARG; }
    if (mv > ctx->max_mv) { mv = ctx->max_mv; }
    if (ma > ctx->max_ma) { ma = ctx->max_ma; }
    vcode = (uint16_t)((((mv / 100u) & 0x7Fu) << 3) | ((ma / 1000u) & 0x07u));
    /* Send opcode and 10-bit V/I payload as separate words so neither corrupts the other */
    err = ctx->hw->vooc_xfer_word(ctx->hw->ctx, VOOC_CMD_SET_VI, 10u, &rx);
    if (err != FASTCHG_OK) { return err; }
    err = ctx->hw->vooc_xfer_word(ctx->hw->ctx, (uint16_t)(vcode & 0x03FFu), 10u, &rx);
    if (err != FASTCHG_OK) { return err; }
    ctx->req_mv = (uint16_t)mv;
    ctx->req_ma = (uint16_t)ma;
    return FASTCHG_OK;
}

void vendor_vooc_tick(vendor_vooc_ctx_t *ctx, uint32_t now_ms) {
    uint16_t rx = 0u;
    if (!ctx || !ctx->hw || !ctx->hw->vooc_xfer_word || ctx->state != VOOC_STATE_READY) { return; }
    if ((now_ms - ctx->wdt_ts_ms) >= VOOC_WDT_MS) {
        ctx->wdt_ts_ms = now_ms;
        if (ctx->hw->vooc_xfer_word(ctx->hw->ctx, VOOC_CMD_WATCHDOG, 10u, &rx) != FASTCHG_OK) {
            if (++ctx->wdt_fail_cnt >= 3u) { ctx->authenticated = false; ctx->state = VOOC_STATE_ERROR; }
        } else {
            ctx->wdt_fail_cnt = 0u;
        }
    }
}

#else
typedef int fastchg_vendor_vooc_disabled_t;
#endif
