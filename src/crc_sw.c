#include "fastchg/crc.h"
#include "fastchg/config.h"
#include "fastchg/vendor.h"

uint8_t fastchg_crc8_sw(uint8_t poly, uint8_t init, const uint8_t *data, size_t len) {
    uint8_t crc = init;
    size_t i;
    uint8_t b;
    if (!data) {
        return crc;
    }
    for (i = 0; i < len; ++i) {
        crc ^= data[i];
        for (b = 0; b < 8u; ++b) {
            if ((crc & 0x80u) != 0u) {
                crc = (uint8_t)((crc << 1) ^ poly);
            } else {
                crc = (uint8_t)(crc << 1);
            }
        }
    }
    return crc;
}

uint16_t fastchg_crc16_ccitt_sw(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFu;
    size_t i;
    uint8_t b;
    if (!data) {
        return crc;
    }
    for (i = 0; i < len; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (b = 0; b < 8u; ++b) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

uint32_t fastchg_crc32_pd_sw(const uint8_t *data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    size_t i;
    uint8_t b;
    if (!data) {
        return crc ^ 0xFFFFFFFFu;
    }
    for (i = 0; i < len; ++i) {
        crc ^= (uint32_t)data[i];
        for (b = 0; b < 8u; ++b) {
            if ((crc & 1u) != 0u) {
                crc = (crc >> 1) ^ 0xEDB88320u; /* Reflected 0x04C11DB7 */
            } else {
                crc >>= 1;
            }
        }
    }
    return crc ^ 0xFFFFFFFFu;
}

fastchg_err_t fastchg_vendor_default_mac(const uint8_t key[FASTCHG_VENDOR_KEY_LEN],
                                         const uint8_t *challenge, size_t challenge_len,
                                         uint8_t *resp, size_t resp_len) {
    uint8_t buf[32];
    volatile uint8_t *vbuf = buf;
    size_t i;
    uint32_t h1, h2;
    if (!key || !challenge || !resp || resp_len == 0u || challenge_len > 16u) {
        return FASTCHG_ERR_INVALID_ARG;
    }
    for (i = 0; i < FASTCHG_VENDOR_KEY_LEN; ++i) { buf[i] = (uint8_t)(key[i] ^ 0x5Au); }
    for (i = 0; i < challenge_len; ++i) { buf[16u + i] = (uint8_t)(challenge[i] ^ key[i % FASTCHG_VENDOR_KEY_LEN]); }
    h1 = fastchg_crc32_pd_sw(buf, 16u + challenge_len);
    for (i = 0; i < 16u + challenge_len; ++i) { buf[i] = (uint8_t)(buf[i] ^ 0xA5u); }
    h2 = fastchg_crc32_pd_sw(buf, 16u + challenge_len);
    for (i = 0; i < resp_len; ++i) {
        uint32_t w = ((i & 4u) == 0u) ? h1 : h2;
        resp[i] = (uint8_t)((w >> ((i & 3u) * 8u)) & 0xFFu);
    }
    for (i = 0; i < sizeof(buf); ++i) { vbuf[i] = 0u; }
    return FASTCHG_OK;
}

#if !FASTCHG_USE_HW_CRC
uint8_t fastchg_crc8_ufcs(const uint8_t *data, size_t len) {
    return fastchg_crc8_sw(0x29u, 0x00u, data, len);
}

uint8_t fastchg_crc8_custom(uint8_t poly, uint8_t init, const uint8_t *data, size_t len) {
    return fastchg_crc8_sw(poly, init, data, len);
}

uint16_t fastchg_crc16_ccitt(const uint8_t *data, size_t len) {
    return fastchg_crc16_ccitt_sw(data, len);
}

uint32_t fastchg_crc32_pd(const uint8_t *data, size_t len) {
    return fastchg_crc32_pd_sw(data, len);
}
#endif
