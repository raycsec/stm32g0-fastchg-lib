#ifndef FASTCHG_VENDOR_H
#define FASTCHG_VENDOR_H

#include <stdint.h>
#include <stdbool.h>
#include "fastchg/types.h"
#include "fastchg/hal_ops.h"
#include "fastchg/vendor_keys.h"
#if FASTCHG_ENABLE_PD
#include "fastchg/pd_prl.h"
#endif

fastchg_err_t fastchg_vendor_default_mac(const uint8_t key[FASTCHG_VENDOR_KEY_LEN],
                                         const uint8_t *challenge, size_t challenge_len,
                                         uint8_t *resp, size_t resp_len);

#if FASTCHG_ENABLE_XIAOMI
typedef enum {
    XIAOMI_STATE_IDLE = 0,
    XIAOMI_STATE_DISCOVER,
    XIAOMI_STATE_WAIT_NONCE,
    XIAOMI_STATE_WAIT_VERIFY,
    XIAOMI_STATE_WAIT_CAP,
    XIAOMI_STATE_READY,
    XIAOMI_STATE_ERROR
} vendor_xiaomi_state_t;

typedef struct {
    pd_prl_t *prl;
    const fastchg_vendor_keys_t *keys;
    uint32_t adapter_id;
    uint32_t hb_ts_ms;
    uint32_t state_ts_ms;
    uint16_t max_mv;
    uint16_t max_ma;
    uint16_t req_mv;
    uint16_t req_ma;
    uint8_t  state;
    uint8_t  wdt_fail_cnt;
    bool     authenticated;
} vendor_xiaomi_ctx_t;

void vendor_xiaomi_init(vendor_xiaomi_ctx_t *ctx, pd_prl_t *prl, const fastchg_vendor_keys_t *keys);
fastchg_err_t vendor_xiaomi_start(vendor_xiaomi_ctx_t *ctx, uint32_t now_ms);
fastchg_err_t vendor_xiaomi_request_vi(vendor_xiaomi_ctx_t *ctx, uint32_t mv, uint32_t ma);
void vendor_xiaomi_on_uvdm_rx(vendor_xiaomi_ctx_t *ctx, uint16_t svid, const uint32_t *vdos, uint8_t count);
void vendor_xiaomi_tick(vendor_xiaomi_ctx_t *ctx, uint32_t now_ms);
#endif

#if FASTCHG_ENABLE_VOOC
typedef enum {
    VOOC_STATE_IDLE = 0,
    VOOC_STATE_SYNC,
    VOOC_STATE_ADAPTER_ID,
    VOOC_STATE_AUTH,
    VOOC_STATE_READY,
    VOOC_STATE_ERROR
} vendor_vooc_state_t;

typedef struct {
    const fastchg_dpdm_hal_t *hw;
    const fastchg_vendor_keys_t *keys;
    uint32_t wdt_ts_ms;
    uint16_t max_mv;
    uint16_t max_ma;
    uint16_t req_mv;
    uint16_t req_ma;
    uint8_t  state;
    uint8_t  adapter_id;
    uint8_t  wdt_fail_cnt;
    bool     is_supervooc;
    bool     authenticated;
} vendor_vooc_ctx_t;

void vendor_vooc_init(vendor_vooc_ctx_t *ctx, const fastchg_dpdm_hal_t *hw, const fastchg_vendor_keys_t *keys);
fastchg_err_t vendor_vooc_handshake(vendor_vooc_ctx_t *ctx, uint32_t now_ms);
fastchg_err_t vendor_vooc_set_vi(vendor_vooc_ctx_t *ctx, uint32_t mv, uint32_t ma);
void vendor_vooc_tick(vendor_vooc_ctx_t *ctx, uint32_t now_ms);
#endif

#if FASTCHG_ENABLE_VIVO
typedef enum {
    VIVO_STATE_IDLE = 0,
    VIVO_STATE_IDENTIFY,
    VIVO_STATE_AUTH,
    VIVO_STATE_READY,
    VIVO_STATE_ERROR
} vendor_vivo_state_t;

typedef struct {
    const fastchg_dpdm_hal_t *hw;
    const fastchg_vendor_keys_t *keys;
    uint32_t hb_ts_ms;
    uint16_t adapter_ver;
    uint16_t max_mv;
    uint16_t max_ma;
    uint16_t req_mv;
    uint16_t req_ma;
    uint8_t  state;
    uint8_t  wdt_fail_cnt;
    bool     authenticated;
} vendor_vivo_ctx_t;

void vendor_vivo_init(vendor_vivo_ctx_t *ctx, const fastchg_dpdm_hal_t *hw, const fastchg_vendor_keys_t *keys);
fastchg_err_t vendor_vivo_handshake(vendor_vivo_ctx_t *ctx, uint32_t now_ms);
fastchg_err_t vendor_vivo_set_vi(vendor_vivo_ctx_t *ctx, uint32_t mv, uint32_t ma);
void vendor_vivo_tick(vendor_vivo_ctx_t *ctx, uint32_t now_ms);
#endif

#if FASTCHG_ENABLE_SCP
typedef enum {
    SCP_STATE_IDLE = 0,
    SCP_STATE_PROBE,
    SCP_STATE_AUTH,
    SCP_STATE_READY,
    SCP_STATE_ERROR
} vendor_scp_state_t;

typedef struct {
    const fastchg_dpdm_hal_t *hw;
    const fastchg_vendor_keys_t *keys;
    uint32_t wdt_ts_ms;
    uint16_t cable_mohm;
    int16_t  adapter_temp_c;
    uint16_t max_mv;
    uint16_t max_ma;
    uint16_t req_mv;
    uint16_t req_ma;
    uint8_t  state;
    uint8_t  adapter_class;
    uint8_t  wdt_fail_cnt;
    bool     authenticated;
} vendor_scp_ctx_t;

void vendor_scp_init(vendor_scp_ctx_t *ctx, const fastchg_dpdm_hal_t *hw, const fastchg_vendor_keys_t *keys);
fastchg_err_t vendor_scp_handshake(vendor_scp_ctx_t *ctx, uint32_t now_ms);
fastchg_err_t vendor_scp_set_vi(vendor_scp_ctx_t *ctx, uint32_t mv, uint32_t ma);
void vendor_scp_tick(vendor_scp_ctx_t *ctx, uint32_t now_ms);
#endif

#endif
