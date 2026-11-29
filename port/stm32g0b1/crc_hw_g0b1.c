#include "fastchg/crc.h"
#include "fastchg/config.h"
#include "stm32g0b1_regs.h"

#if FASTCHG_USE_HW_CRC

static void g0b1_crc_enable_clk(void) {
    if ((G0B1_RCC->AHBENR & (1u << 12)) == 0u) { G0B1_RCC->AHBENR |= (1u << 12); (void)G0B1_RCC->AHBENR; } /* CRCEN */
    (void)G0B1_RCC->AHBENR;         /* RM0444 §5.2.15 2-AHB-cycle readback barrier */
}

/* Note: STM32 hardware CRC peripheral is not reentrant across ISR/main; call from main context only. */
uint8_t fastchg_crc8_custom(uint8_t poly, uint8_t init, const uint8_t *data, size_t len) {
    size_t i;
    if (!data) { return init; }
    /* RM0444 §14.4.5: STM32 CRC_POL only supports odd polynomials; fall back to SW for even */
    if ((poly & 1u) == 0u) {
        return fastchg_crc8_sw(poly, init, data, len);
    }
    g0b1_crc_enable_clk();
    G0B1_CRC->POL = (uint32_t)poly;
    G0B1_CRC->INIT = (uint32_t)init;
    G0B1_CRC->CR = G0B1_CRC_CR_POLYSIZE_8 | G0B1_CRC_CR_RESET;
#if defined(FASTCHG_STM32G0B1_SIM_MMIO)
    {
        uint8_t crc = init, b;
        for (i = 0; i < len; ++i) {
            crc ^= data[i];
            for (b = 0; b < 8u; ++b) {
                crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ poly) : (uint8_t)(crc << 1);
            }
        }
        G0B1_CRC->DR = crc;
        return crc;
    }
#else
    {
        volatile uint8_t *dr8 = (volatile uint8_t *)&G0B1_CRC->DR;
        for (i = 0; i < len; ++i) { *dr8 = data[i]; }
        return (uint8_t)(G0B1_CRC->DR & 0xFFu);
    }
#endif
}

uint8_t fastchg_crc8_ufcs(const uint8_t *data, size_t len) {
    return fastchg_crc8_custom(0x29u, 0x00u, data, len);
}

uint16_t fastchg_crc16_ccitt(const uint8_t *data, size_t len) {
    size_t i;
    if (!data) { return 0xFFFFu; }
    g0b1_crc_enable_clk();
    G0B1_CRC->POL = 0x1021u;
    G0B1_CRC->INIT = 0xFFFFu;
    G0B1_CRC->CR = G0B1_CRC_CR_POLYSIZE_16 | G0B1_CRC_CR_RESET;
#if defined(FASTCHG_STM32G0B1_SIM_MMIO)
    {
        uint16_t crc = 0xFFFFu;
        uint8_t b;
        for (i = 0; i < len; ++i) {
            crc ^= (uint16_t)((uint16_t)data[i] << 8);
            for (b = 0; b < 8u; ++b) {
                crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
            }
        }
        G0B1_CRC->DR = crc;
        return crc;
    }
#else
    {
        volatile uint8_t *dr8 = (volatile uint8_t *)&G0B1_CRC->DR;
        for (i = 0; i < len; ++i) { *dr8 = data[i]; }
        return (uint16_t)(G0B1_CRC->DR & 0xFFFFu);
    }
#endif
}

uint32_t fastchg_crc32_pd(const uint8_t *data, size_t len) {
    size_t i;
    if (!data) { return 0u; }
    g0b1_crc_enable_clk();
    G0B1_CRC->POL = 0x04C11DB7u;
    G0B1_CRC->INIT = 0xFFFFFFFFu;
    G0B1_CRC->CR = G0B1_CRC_CR_POLYSIZE_32 | G0B1_CRC_CR_REV_IN_BYTE |
                   G0B1_CRC_CR_REV_OUT | G0B1_CRC_CR_RESET;
#if defined(FASTCHG_STM32G0B1_SIM_MMIO)
    {
        uint32_t crc = 0xFFFFFFFFu;
        uint8_t b;
        for (i = 0; i < len; ++i) {
            crc ^= (uint32_t)data[i];
            for (b = 0; b < 8u; ++b) {
                crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
            }
        }
        G0B1_CRC->DR = crc;
        return crc ^ 0xFFFFFFFFu;
    }
#else
    {
        volatile uint8_t *dr8 = (volatile uint8_t *)&G0B1_CRC->DR;
        for (i = 0; i < len; ++i) { *dr8 = data[i]; }
        return G0B1_CRC->DR ^ 0xFFFFFFFFu;
    }
#endif
}

#else
typedef int fastchg_crc_hw_disabled_t;
#endif
