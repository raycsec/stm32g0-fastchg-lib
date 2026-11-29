#ifndef FASTCHG_VENDOR_KEYS_H
#define FASTCHG_VENDOR_KEYS_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "fastchg/types.h"

#define FASTCHG_VENDOR_KEY_LEN 16u

typedef fastchg_err_t (*fastchg_vendor_sign_fn)(
    const uint8_t key[FASTCHG_VENDOR_KEY_LEN],
    const uint8_t *challenge,
    size_t challenge_len,
    uint8_t *response_out,
    size_t response_len,
    void *user_ctx
);

/* Runtime key container (zero hardcoded OEM secrets; includes UFCS >40W auth key slot) */
typedef struct {
    uint8_t xiaomi_key[FASTCHG_VENDOR_KEY_LEN];
    bool xiaomi_key_loaded;
    fastchg_vendor_sign_fn xiaomi_sign_cb;

    uint8_t vooc_key[FASTCHG_VENDOR_KEY_LEN];
    bool vooc_key_loaded;
    fastchg_vendor_sign_fn vooc_sign_cb;

    uint8_t vivo_key[FASTCHG_VENDOR_KEY_LEN];
    bool vivo_key_loaded;
    fastchg_vendor_sign_fn vivo_sign_cb;

    uint8_t huawei_scp_key[FASTCHG_VENDOR_KEY_LEN];
    bool huawei_scp_key_loaded;
    fastchg_vendor_sign_fn huawei_scp_sign_cb;

    uint8_t ufcs_key[FASTCHG_VENDOR_KEY_LEN];
    bool ufcs_key_loaded;
    fastchg_vendor_sign_fn ufcs_sign_cb;

    void *crypto_user_ctx;
} fastchg_vendor_keys_t;

static inline void fastchg_vendor_keys_init_placeholder(fastchg_vendor_keys_t *keys) {
    size_t i;
    if (!keys) { return; }
    for (i = 0; i < FASTCHG_VENDOR_KEY_LEN; ++i) {
        keys->xiaomi_key[i] = 0u;
        keys->vooc_key[i] = 0u;
        keys->vivo_key[i] = 0u;
        keys->huawei_scp_key[i] = 0u;
        keys->ufcs_key[i] = 0u;
    }
    keys->xiaomi_key_loaded = false; keys->xiaomi_sign_cb = NULL;
    keys->vooc_key_loaded = false;   keys->vooc_sign_cb = NULL;
    keys->vivo_key_loaded = false;   keys->vivo_sign_cb = NULL;
    keys->huawei_scp_key_loaded = false; keys->huawei_scp_sign_cb = NULL;
    keys->ufcs_key_loaded = false;   keys->ufcs_sign_cb = NULL;
    keys->crypto_user_ctx = NULL;
}

#endif
