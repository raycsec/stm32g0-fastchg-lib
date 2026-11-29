#include "fastchg/crc.h"
#include "fastchg/config.h"
#include "stm32g0b1_regs.h"

#if FASTCHG_USE_HW_CRC

#ifdef FASTCHG_STM32G0B1_SIM_MMIO
/* The host simulation MMIO block cannot emulate the CRC polynomial engine.
   Delegate to the always-present software reference so that builds with
   FASTCHG_USE_HW_CRC=ON still link and produce meaningful test vectors. */
uint8_t fastchg_crc8_custom(uint8_t poly, uint8_t init, const uint8_t *data, size_t len) {
    return fastchg_crc8_sw(poly, init, data, len);
}

uint8_t fastchg_crc8_ufcs(const uint8_t *data, size_t len) {
    return fastchg_crc8_sw(0x29u, 0x00u, data, len);
}

uint16_t fastchg_crc16_ccitt(const uint8_t *data, size_t len) {
    return fastchg_crc16_ccitt_sw(data, len);
}

uint32_t fastchg_crc32_pd(const uint8_t *data, size_t len) {
    return fastchg_crc32_pd_sw(data, len);
}

#else
static void g0b1_crc_enable_clk(void) {
    G0B1_RCC->AHBENR |= (1u << 12); /* CRCEN */
}

uint8_t fastchg_crc8_custom(uint8_t poly, uint8_t init, const uint8_t *data, size_t len) {
    size_t i;
    volatile uint8_t *dr8 = (volatile uint8_t *)&G0B1_CRC->DR;
    if (!data) {
        return init;
    }
    g0b1_crc_enable_clk();
    G0B1_CRC->POL = (uint32_t)poly;
    G0B1_CRC->INIT = (uint32_t)init;
    G0B1_CRC->CR = G0B1_CRC_CR_POLYSIZE_8 | G0B1_CRC_CR_RESET;
    for (i = 0; i < len; ++i) {
        *dr8 = data[i];
    }
    return (uint8_t)(G0B1_CRC->DR & 0xFFu);
}

uint8_t fastchg_crc8_ufcs(const uint8_t *data, size_t len) {
    return fastchg_crc8_custom(0x29u, 0x00u, data, len);
}

uint16_t fastchg_crc16_ccitt(const uint8_t *data, size_t len) {
    size_t i;
    volatile uint8_t *dr8 = (volatile uint8_t *)&G0B1_CRC->DR;
    if (!data) {
        return 0xFFFFu;
    }
    g0b1_crc_enable_clk();
    G0B1_CRC->POL = 0x1021u;
    G0B1_CRC->INIT = 0xFFFFu;
    G0B1_CRC->CR = G0B1_CRC_CR_POLYSIZE_16 | G0B1_CRC_CR_RESET;
    for (i = 0; i < len; ++i) {
        *dr8 = data[i];
    }
    return (uint16_t)(G0B1_CRC->DR & 0xFFFFu);
}

uint32_t fastchg_crc32_pd(const uint8_t *data, size_t len) {
    size_t i;
    volatile uint8_t *dr8 = (volatile uint8_t *)&G0B1_CRC->DR;
    if (!data) {
        return 0u;
    }
    g0b1_crc_enable_clk();
    G0B1_CRC->POL = 0x04C11DB7u;
    G0B1_CRC->INIT = 0xFFFFFFFFu;
    G0B1_CRC->CR = G0B1_CRC_CR_POLYSIZE_32 | G0B1_CRC_CR_REV_IN_BYTE |
                   G0B1_CRC_CR_REV_OUT | G0B1_CRC_CR_RESET;
    for (i = 0; i < len; ++i) {
        *dr8 = data[i];
    }
    return G0B1_CRC->DR ^ 0xFFFFFFFFu;
}

#endif /* FASTCHG_STM32G0B1_SIM_MMIO */

#endif
