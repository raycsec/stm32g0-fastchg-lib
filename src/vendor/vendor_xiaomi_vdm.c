#include <string.h>
#include "fastchg/vendor.h"
#include "fastchg/crc.h"
#if FASTCHG_ENABLE_PD
#include "fastchg/pd_defs.h"
#endif

#if FASTCHG_ENABLE_XIAOMI

#define MI_UVDM_CMD_GET_ID      0x01u
#define MI_UVDM_CMD_CHALLENGE   0x02u
#define MI_UVDM_CMD_VERIFY      0x03u
#define MI_UVDM_CMD_GET_CAP     0x04u
#define MI_UVDM_CMD_SET_PDO     0x05u
#define MI_UVDM_CMD_HEARTBEAT   0x06u
#define MI_HEARTBEAT_MS         2000u

static uint32_t mi_uvdm_hdr(uint8_t cmd, uint8_t seq) {
    return ((uint32_t)PD_SVID_XIAOMI << 16) | ((uint32_t)(seq & 0x7Fu) << 8) | (uint32_t)cmd;
}

void vendor_xiaomi_init(vendor_xiaomi_ctx_t *ctx, pd_prl_t *prl, const fastchg_vendor_keys_t *keys) {
    if (!ctx) { return; }
    memset(ctx, 0, sizeof(*ctx));
    ctx->prl = prl;
    ctx->keys = keys;
    ctx->state = XIAOMI_STATE_IDLE;
}

fastchg_err_t vendor_xiaomi_start(vendor_xiaomi_ctx_t *ctx, uint32_t now_ms) {
    uint32_t vdo;
    if (!ctx || !ctx->prl || !ctx->keys) { return FASTCHG_ERR_INVALID_ARG; }
    if (!ctx->keys->xiaomi_key_loaded) { return FASTCHG_ERR_KEY_NOT_SET; }
    ctx->authenticated = false;
    ctx->state = XIAOMI_STATE_DISCOVER;
    ctx->state_ts_ms = now_ms;
    vdo = mi_uvdm_hdr(MI_UVDM_CMD_GET_ID, 1u);
    return pd_prl_send_data(ctx->prl, FASTCHG_SOP, PD_DATA_VDM, &vdo, 1u);
}

void vendor_xiaomi_on_uvdm_rx(vendor_xiaomi_ctx_t *ctx, uint16_t svid,
                              const uint32_t *vdos, uint8_t count) {
    uint8_t cmd;
    if (!ctx || !ctx->prl || !ctx->keys || svid != PD_SVID_XIAOMI || !vdos || count == 0u) { return; }
    cmd = (uint8_t)(vdos[0] & 0xFFu);

    if (cmd == MI_UVDM_CMD_GET_ID && count >= 2u && ctx->state == XIAOMI_STATE_DISCOVER) {
        uint32_t req[2];
        ctx->adapter_id = vdos[1];
        ctx->state = XIAOMI_STATE_WAIT_NONCE;
        req[0] = mi_uvdm_hdr(MI_UVDM_CMD_CHALLENGE, 2u);
        req[1] = ctx->adapter_id;
        if (pd_prl_send_data(ctx->prl, FASTCHG_SOP, PD_DATA_VDM, req, 2u) != FASTCHG_OK) {
            ctx->state = XIAOMI_STATE_ERROR;
        }
    } else if (cmd == MI_UVDM_CMD_CHALLENGE && count >= 3u && ctx->state == XIAOMI_STATE_WAIT_NONCE) {
        uint8_t nonce[8], sig[8];
        volatile uint8_t *vn = nonce, *vs = sig;
        uint32_t resp[3];
        size_t k;
        fastchg_err_t err;
        if (!ctx->keys->xiaomi_key_loaded) { ctx->state = XIAOMI_STATE_ERROR; return; }
        pd_le32_write(&nonce[0], vdos[1]);
        pd_le32_write(&nonce[4], vdos[2]);
        err = ctx->keys->xiaomi_sign_cb
                  ? ctx->keys->xiaomi_sign_cb(ctx->keys->xiaomi_key, nonce, 8u, sig, 8u, ctx->keys->crypto_user_ctx)
                  : fastchg_vendor_default_mac(ctx->keys->xiaomi_key, nonce, 8u, sig, 8u);
        if (err != FASTCHG_OK) {
            for (k = 0; k < 8u; ++k) { vn[k] = 0u; vs[k] = 0u; }
            ctx->state = XIAOMI_STATE_ERROR;
            return;
        }
        resp[0] = mi_uvdm_hdr(MI_UVDM_CMD_VERIFY, 3u);
        resp[1] = pd_le32_read(&sig[0]);
        resp[2] = pd_le32_read(&sig[4]);
        for (k = 0; k < 8u; ++k) { vn[k] = 0u; vs[k] = 0u; }
        ctx->state = XIAOMI_STATE_WAIT_VERIFY;
        if (pd_prl_send_data(ctx->prl, FASTCHG_SOP, PD_DATA_VDM, resp, 3u) != FASTCHG_OK) {
            ctx->state = XIAOMI_STATE_ERROR;
        }
    } else if (cmd == MI_UVDM_CMD_VERIFY && count >= 2u && ctx->state == XIAOMI_STATE_WAIT_VERIFY) {
        if (ctx->keys->xiaomi_key_loaded && vdos[1] == 1u) {
            uint32_t req = mi_uvdm_hdr(MI_UVDM_CMD_GET_CAP, 4u);
            ctx->authenticated = true;
            ctx->state = XIAOMI_STATE_WAIT_CAP;
            if (pd_prl_send_data(ctx->prl, FASTCHG_SOP, PD_DATA_VDM, &req, 1u) != FASTCHG_OK) {
                ctx->authenticated = false;
                ctx->state = XIAOMI_STATE_ERROR;
            }
        } else {
            ctx->authenticated = false;
            ctx->state = XIAOMI_STATE_ERROR;
        }
    } else if (cmd == MI_UVDM_CMD_GET_CAP && count >= 2u && ctx->state == XIAOMI_STATE_WAIT_CAP && ctx->authenticated) {
        ctx->max_mv = (uint16_t)((vdos[1] >> 16) & 0xFFFFu);
        ctx->max_ma = (uint16_t)(vdos[1] & 0xFFFFu);
        ctx->wdt_fail_cnt = 0u;
        ctx->state = XIAOMI_STATE_READY;
    }
}

fastchg_err_t vendor_xiaomi_request_vi(vendor_xiaomi_ctx_t *ctx, uint32_t mv, uint32_t ma) {
    uint32_t req[2];
    if (!ctx || !ctx->prl || !ctx->keys) { return FASTCHG_ERR_INVALID_ARG; }
    if (!ctx->keys->xiaomi_key_loaded) { return FASTCHG_ERR_KEY_NOT_SET; }
    if (!ctx->authenticated || ctx->state != XIAOMI_STATE_READY) { return FASTCHG_ERR_NOT_READY; }
    if (mv == 0u || ma == 0u) { return FASTCHG_ERR_INVALID_ARG; }
    if (ctx->max_mv > 0u && mv > ctx->max_mv) { mv = ctx->max_mv; }
    if (ctx->max_ma > 0u && ma > ctx->max_ma) { ma = ctx->max_ma; }
    if (mv > 65535u) { mv = 65535u; }
    if (ma > 65535u) { ma = 65535u; }
    req[0] = mi_uvdm_hdr(MI_UVDM_CMD_SET_PDO, 5u);
    req[1] = ((mv & 0xFFFFu) << 16) | (ma & 0xFFFFu);
    {
        fastchg_err_t err = pd_prl_send_data(ctx->prl, FASTCHG_SOP, PD_DATA_VDM, req, 2u);
        if (err == FASTCHG_OK) { ctx->req_mv = (uint16_t)mv; ctx->req_ma = (uint16_t)ma; }
        return err;
    }
}

void vendor_xiaomi_tick(vendor_xiaomi_ctx_t *ctx, uint32_t now_ms) {
    if (!ctx || !ctx->prl) { return; }
    if (ctx->state != XIAOMI_STATE_IDLE && ctx->state != XIAOMI_STATE_READY && ctx->state != XIAOMI_STATE_ERROR) {
        if ((now_ms - ctx->state_ts_ms) >= 3000u) {
            ctx->authenticated = false;
            ctx->state = XIAOMI_STATE_ERROR;
        }
        return;
    }
    if (ctx->state != XIAOMI_STATE_READY) { return; }
    if (!ctx->prl->tx_in_flight && (now_ms - ctx->hb_ts_ms) >= MI_HEARTBEAT_MS) {
        uint32_t hb = mi_uvdm_hdr(MI_UVDM_CMD_HEARTBEAT, 6u);
        ctx->hb_ts_ms = now_ms;
        if (pd_prl_send_data(ctx->prl, FASTCHG_SOP, PD_DATA_VDM, &hb, 1u) != FASTCHG_OK) {
            if (++ctx->wdt_fail_cnt >= 3u) { ctx->authenticated = false; ctx->state = XIAOMI_STATE_ERROR; }
        } else {
            ctx->wdt_fail_cnt = 0u;
        }
    }
}

#else
typedef int fastchg_vendor_xiaomi_disabled_t;
#endif
