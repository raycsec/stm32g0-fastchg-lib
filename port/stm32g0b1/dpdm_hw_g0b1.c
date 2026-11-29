#include <string.h>
#include "fastchg_port_g0b1.h"
#include "stm32g0b1_regs.h"

/* CH442E Mux pins: PB0 = IN (0=MCU Ch0, 1=USB Hub Ch1), PB1 = /OE (0=En, 1=Hi-Z) */
#define G0B1_MUX_IN_BIT  (1u << 0)
#define G0B1_MUX_OE_BIT  (1u << 1)

/* PA0 (VBUS), PA2 (IBUS), PA4 (D+), PA5 (D- / USART3_TX AF4) bit masks */
#define G0B1_GPIOA_ANALOG_MODER_MASK  ((3u << 0) | (3u << 4) | (3u << 8) | (3u << 10))
#define G0B1_GPIOA_DPDM_MODER_MASK    ((3u << 8) | (3u << 10))

#ifndef FASTCHG_STM32G0B1_SIM_MMIO
#define G0B1_POLL_GUARD_MAX           200000u
#endif

#if !defined(FASTCHG_STM32G0B1_SIM_MMIO) && (defined(__ARM_ARCH) || defined(__arm__))
static inline uint32_t g0b1_dpdm_irq_save(void) {
    uint32_t primask;
    __asm volatile ("mrs %0, primask\n cpsid i" : "=r"(primask) :: "memory");
    return primask;
}
static inline void g0b1_dpdm_irq_restore(uint32_t primask) {
    if ((primask & 1u) == 0u) {
        __asm volatile ("cpsie i" ::: "memory");
    }
}
#else
static uint32_t g0b1_dpdm_irq_save(void) { return 0u; }
static void g0b1_dpdm_irq_restore(uint32_t primask) { (void)primask; }
#endif

static void g0b1_tim3_cancel_qc_pulse(fastchg_g0b1_port_t *port) {
    uint32_t irq_state = g0b1_dpdm_irq_save();
    G0B1_TIM3->DIER &= ~1u;
    G0B1_TIM3->CR1 = 0u;
    G0B1_TIM3->SR = 0u;
    if (port) {
        port->qc_pulse_active = false;
    }
    g0b1_dpdm_irq_restore(irq_state);
}

static uint32_t g0b1_sysclk(const fastchg_g0b1_port_t *port) {
    return (port && port->sysclk_hz >= 1000000u) ? port->sysclk_hz : 64000000u;
}

static uint16_t g0b1_tim3_1us_psc(const fastchg_g0b1_port_t *port) {
    uint32_t mhz = g0b1_sysclk(port) / 1000000u;
    return (mhz > 1u) ? (uint16_t)(mhz - 1u) : 0u;
}

static uint32_t g0b1_tim2_1ms_psc(const fastchg_g0b1_port_t *port) {
    uint32_t khz = g0b1_sysclk(port) / 1000u;
    return (khz > 1u) ? (khz - 1u) : 0u;
}

static void g0b1_usart3_arm_rx_dma(fastchg_g0b1_port_t *port, uint16_t cap);

static uint32_t g0b1_usart_brr(const fastchg_g0b1_port_t *port, uint32_t baud) {
    uint32_t clk = g0b1_sysclk(port);
    if (baud == 0u) { baud = 115200u; }
    return (clk + (baud / 2u)) / baud;
}

void fastchg_g0b1_set_sysclk(fastchg_g0b1_port_t *port, uint32_t sysclk_hz) {
    if (port && sysclk_hz >= 1000000u) {
        port->sysclk_hz = sysclk_hz;
    }
}

static void g0b1_dmamux_set(uint8_t dma1_ch_idx, uint8_t req_id) {
    /* ES0548 §2.5.4 safe DMAMUX channel update */
    G0B1_DMA1->CH[dma1_ch_idx].CCR &= ~1u;
    G0B1_DMAMUX1->CCR[dma1_ch_idx] = 0u;
    G0B1_DMAMUX1->CCR[dma1_ch_idx] = (uint32_t)(req_id & 0x7Fu);
}

static uint16_t mv_to_dac12(uint32_t mv, uint32_t vdda_mv) {
    if (vdda_mv == 0u) {
        vdda_mv = 3300u;
    }
    if (mv >= vdda_mv) {
        return 4095u;
    }
    return (uint16_t)((mv * 4095u) / vdda_mv);
}

static void g0b1_gpioa_dpdm_analog(void) {
    G0B1_RCC->IOPENR |= (1u << 0); /* GPIOA */
    (void)G0B1_RCC->IOPENR;
    /* PA4 (D+) & PA5 (D-) -> Analog (MODER=11b, PUPDR=00b) */
    G0B1_GPIOA->MODER |= G0B1_GPIOA_DPDM_MODER_MASK;
    G0B1_GPIOA->PUPDR &= ~G0B1_GPIOA_DPDM_MODER_MASK;
}

#ifndef FASTCHG_STM32G0B1_SIM_MMIO
static void g0b1_tim3_delay_us(uint16_t us) {
    uint16_t start = (uint16_t)(G0B1_TIM3->CNT & 0xFFFFu);
    uint32_t guard = ((uint32_t)us + 20u) * 64u;
    while ((uint16_t)((uint16_t)(G0B1_TIM3->CNT & 0xFFFFu) - start) < us && --guard > 0u) {}
}
#endif

static fastchg_err_t g0b1_mux_set(void *ctx, fastchg_mux_channel_t ch) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    if (!port) {
        return FASTCHG_ERR_INVALID_ARG;
    }
    G0B1_RCC->IOPENR |= (1u << 1); /* GPIOB */
    (void)G0B1_RCC->IOPENR;
    /* PB0, PB1 push-pull output */
    G0B1_GPIOB->MODER = (G0B1_GPIOB->MODER & ~0x0Fu) | 0x05u;
    if (ch == FASTCHG_MUX_HIZ) {
        G0B1_GPIOB->BSRR = G0B1_MUX_OE_BIT;
    } else if (ch == FASTCHG_MUX_CH1_USB_HUB) {
        G0B1_GPIOB->BSRR = G0B1_MUX_IN_BIT | (G0B1_MUX_OE_BIT << 16);
    } else {
        G0B1_GPIOB->BSRR = (G0B1_MUX_IN_BIT << 16) | (G0B1_MUX_OE_BIT << 16);
    }
    port->mux_ch = ch;
    return FASTCHG_OK;
}

static fastchg_mux_channel_t g0b1_mux_get(void *ctx) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    return port ? port->mux_ch : FASTCHG_MUX_HIZ;
}

void fastchg_g0b1_adc_awd_init(fastchg_g0b1_port_t *port, uint16_t vbus_ovp_raw, uint16_t ibus_ocp_raw) {
#ifndef FASTCHG_STM32G0B1_SIM_MMIO
    uint32_t guard;
#endif
    if (!port) {
        return;
    }
    G0B1_RCC->IOPENR  |= (1u << 0);               /* GPIOA */
    G0B1_RCC->APBENR2 |= (1u << 20) | (1u << 11); /* ADCEN, TIM1EN */
    G0B1_RCC->AHBENR  |= (1u << 0);               /* DMA1EN */
    (void)G0B1_RCC->APBENR2;

    /* PA0 (VBUS), PA2 (IBUS), PA4 (D+), PA5 (D-) -> Analog (MODER=11b, PUPDR=00b) */
    G0B1_GPIOA->MODER |= G0B1_GPIOA_ANALOG_MODER_MASK;
    G0B1_GPIOA->PUPDR &= ~G0B1_GPIOA_ANALOG_MODER_MASK;

    /* ES0548 §2.6.2 & RM0444 §15.3.4: stop ongoing conversion & disable ADC before CFGR1/2 */
    if ((G0B1_ADC1->CR & (1u << 2)) != 0u) {
        G0B1_ADC1->CR |= (1u << 4); /* ADSTP */
#ifndef FASTCHG_STM32G0B1_SIM_MMIO
        guard = G0B1_POLL_GUARD_MAX;
        while ((G0B1_ADC1->CR & (1u << 4)) != 0u && --guard > 0u) {}
#endif
    }
    if ((G0B1_ADC1->CR & 1u) != 0u) {
        G0B1_ADC1->CR |= (1u << 1); /* ADDIS */
#ifndef FASTCHG_STM32G0B1_SIM_MMIO
        guard = G0B1_POLL_GUARD_MAX;
        while ((G0B1_ADC1->CR & 1u) != 0u && --guard > 0u) {}
#endif
    }
    /* RM0444 §15.3.1-2: DMAEN must be 0 and CKMODE=01b (PCLK/2 <= 35 MHz) BEFORE ADCAL */
    G0B1_ADC1->CFGR1 &= ~1u;
    G0B1_ADC1->CFGR2 = (1u << 30);
    /* Enable ADC voltage regulator (ADVREGEN = bit 28) & calibrate per RM0444 §15.3.1 */
    G0B1_ADC1->CR |= (1u << 28);
#ifndef FASTCHG_STM32G0B1_SIM_MMIO
    {
        uint32_t iters = g0b1_sysclk(port) / 40000u; /* >= 25 us at any sysclk (tADCVREG_STUP = 20 us) */
        volatile uint32_t d;
        if (iters < 400u) { iters = 400u; }
        for (d = 0u; d < iters; ++d) {}
    }
    G0B1_ADC1->CR |= (1u << 31); /* ADCAL */
    guard = G0B1_POLL_GUARD_MAX;
    while ((G0B1_ADC1->CR & (1u << 31)) != 0u && --guard > 0u) {}
#endif

    /* DMAEN, DMACFG(circular), CONT, AWD1SGL(bit22)=CH0(VBUS), AWD1EN(bit23) */
    G0B1_ADC1->CFGR1 = (1u << 0) | (1u << 1) | (1u << 13) | (1u << 22) | (1u << 23);
    /* Keep CKMODE=01b (PCLK/2) + hardware oversampling: OVSE=1, 16x (OVSR=3), 4-bit shift (OVSS=4) */
    G0B1_ADC1->CFGR2 = (1u << 30) | (1u << 0) | (3u << 2) | (4u << 5);
    /* Sampling time = 39.5 ADC cycles (SMPR=5) for high-impedance VBUS/DPDM resistor dividers */
    G0B1_ADC1->SMPR = 5u;
    G0B1_ADC1->ISR = (1u << 13); /* Clear CCRDY before CHSELR write */
    G0B1_ADC1->CHSELR = (1u << 0) | (1u << 2) | (1u << 4) | (1u << 5); /* PA0/PA2/PA4/PA5 */
#ifndef FASTCHG_STM32G0B1_SIM_MMIO
    guard = G0B1_POLL_GUARD_MAX;
    while ((G0B1_ADC1->ISR & (1u << 13)) == 0u && --guard > 0u) {}
    G0B1_ADC1->ISR = (1u << 13);
#endif
    G0B1_ADC1->AWD1TR = ((uint32_t)(vbus_ovp_raw & 0x0FFFu) << 16);
    G0B1_ADC1->AWD2TR = ((uint32_t)(ibus_ocp_raw & 0x0FFFu) << 16);
    G0B1_ADC1->AWD2CR = (1u << 2); /* AWD2 monitors CH2 (PA2 IBUS) */
    G0B1_ADC1->IER |= (1u << 7) | (1u << 8); /* AWD1IE | AWD2IE */

    /* Route DMA1 Channel 1 (index 0) <- ADC1 (DMAMUX req 5) */
    g0b1_dmamux_set(0u, G0B1_DMAMUX_REQ_ADC1);
    G0B1_DMA1->CH[0].CPAR = (uint32_t)(uintptr_t)&G0B1_ADC1->DR;
    G0B1_DMA1->CH[0].CMAR = (uint32_t)(uintptr_t)port->adc_dma_buf;
    G0B1_DMA1->CH[0].CNDTR = 4u;
    G0B1_DMA1->IFCR = (0xFu << 0); /* Clear Ch1 flags */
    /* CIRC=1, MINC=1, PSIZE=16b, MSIZE=16b, EN=1 */
    G0B1_DMA1->CH[0].CCR = (1u << 5) | (1u << 7) | (1u << 8) | (1u << 10) | 1u;

    /* Link COMP1/2 to TIM1_BKIN (AF1 BKCMP1E|BKCMP2E + BDTR BKE only; AOE=0 keeps fault latched) */
    G0B1_TIM1->AF1 |= (1u << 1) | (1u << 2);
    G0B1_TIM1->BDTR = (G0B1_TIM1->BDTR & ~(1u << 14)) | (1u << 12);
    G0B1_ADC1->ISR = 1u; /* Clear ADRDY */
    G0B1_ADC1->CR |= (1u << 0); /* ADEN */
#ifndef FASTCHG_STM32G0B1_SIM_MMIO
    guard = G0B1_POLL_GUARD_MAX;
    while ((G0B1_ADC1->ISR & 1u) == 0u && --guard > 0u) {}
#endif
    G0B1_ADC1->CR |= (1u << 2); /* ADSTART */
}

static fastchg_err_t g0b1_dpdm_set_mode(void *ctx, fastchg_dpdm_hw_mode_t mode) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    G0B1_RCC->AHBENR  |= (1u << 0);                           /* DMA1EN */
    G0B1_RCC->APBENR1 |= (1u << 29) | (1u << 18) | (1u << 1); /* DAC1, USART3, TIM3 */
    G0B1_RCC->APBENR2 |= (1u << 0);                           /* SYSCFG/COMP */
    (void)G0B1_RCC->APBENR1;

    g0b1_tim3_cancel_qc_pulse(port);
    if (mode == FASTCHG_DPDM_MODE_HIZ) {
        G0B1_DAC1->CR &= ~((1u << 0) | (1u << 16));
        G0B1_USART3->CR1 &= ~1u;
        g0b1_gpioa_dpdm_analog();
    } else if (mode == FASTCHG_DPDM_MODE_DAC_ADC) {
        G0B1_USART3->CR1 &= ~1u;
        g0b1_gpioa_dpdm_analog();
        /* RM0444 §16.7.15: MCR must only be written while EN1 == 0 */
        G0B1_DAC1->CR &= ~(1u << 0);
        G0B1_DAC1->MCR &= ~7u;                   /* MODE1 = 000b (external pin + buffer) */
        G0B1_DAC1->CR |= (1u << 0) | (1u << 16); /* EN1 | EN2 */
    } else if (mode == FASTCHG_DPDM_MODE_UFCS_UART) {
        G0B1_DAC1->CR &= ~((1u << 0) | (1u << 16));
        /* Configure PA5 (D-) as AF4 (USART3_TX) Open-Drain for single-wire half-duplex UFCS */
        G0B1_RCC->IOPENR |= (1u << 0);
        (void)G0B1_RCC->IOPENR;
        G0B1_GPIOA->OTYPER |= (1u << 5);
        G0B1_GPIOA->AFR[0] = (G0B1_GPIOA->AFR[0] & ~(0xFu << 20)) | (4u << 20);
        G0B1_GPIOA->MODER = (G0B1_GPIOA->MODER & ~(3u << 10)) | (2u << 10);
        /* USART3 half-duplex single-wire 115200 bps computed from sysclk_hz + DMA */
        G0B1_USART3->CR1 = 0u;
        G0B1_USART3->BRR = g0b1_usart_brr(port, 115200u);
        G0B1_USART3->CR3 = (1u << 3) | (1u << 6) | (1u << 7); /* HDSEL, DMAR, DMAT */
        g0b1_dmamux_set(1u, G0B1_DMAMUX_REQ_USART3_RX);
        g0b1_dmamux_set(2u, G0B1_DMAMUX_REQ_USART3_TX);
        G0B1_USART3->CR1 = (1u << 0) | (1u << 2); /* UE | RE (TE enabled only during TX) */
        if (port) {
            port->uart_tx_busy = false;
            port->uart_rx_ready = false;
            port->uart_rx_len = 0u;
            if (port->uart_async_mode) {
                g0b1_usart3_arm_rx_dma(port, (uint16_t)sizeof(port->uart_rx_dma_buf));
            }
        }
    } else if (mode == FASTCHG_DPDM_MODE_PULSE_1WIRE || mode == FASTCHG_DPDM_MODE_VOOC_SYNC) {
        G0B1_USART3->CR1 &= ~1u;
        G0B1_DAC1->CR &= ~((1u << 0) | (1u << 16));
        g0b1_gpioa_dpdm_analog();
        /* TIM3 1 us continuous timebase derived from sysclk_hz (explicitly clear sticky OPM bit) */
        G0B1_TIM3->CR1 = 0u;
        G0B1_TIM3->PSC = g0b1_tim3_1us_psc(port);
        G0B1_TIM3->ARR = 0xFFFFu;
        G0B1_TIM3->EGR = 1u;
        G0B1_TIM3->SR = 0u;
        G0B1_TIM3->CR1 = 1u;
    }
    return FASTCHG_OK;
}

static fastchg_err_t g0b1_dpdm_set_dp_mv(void *ctx, int32_t mv) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    if (!port) {
        return FASTCHG_ERR_INVALID_ARG;
    }
    G0B1_RCC->APBENR1 |= (1u << 29); /* DAC1EN */
    (void)G0B1_RCC->APBENR1;
    if (mv < 0) {
        G0B1_DAC1->CR &= ~(1u << 0);
    } else {
        if ((G0B1_DAC1->MCR & 7u) != 0u) {
            /* RM0444 §16.7.15: disable EN1 before changing MCR from internal-only to external pin */
            G0B1_DAC1->CR &= ~(1u << 0);
            G0B1_DAC1->MCR &= ~7u;
        }
        G0B1_DAC1->CR |= (1u << 0);
        G0B1_DAC1->DHR12R1 = mv_to_dac12((uint32_t)mv, port->vdda_mv);
    }
    return FASTCHG_OK;
}

static fastchg_err_t g0b1_dpdm_set_dm_mv(void *ctx, int32_t mv) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    if (!port) {
        return FASTCHG_ERR_INVALID_ARG;
    }
    G0B1_RCC->APBENR1 |= (1u << 29); /* DAC1EN */
    (void)G0B1_RCC->APBENR1;
    if (mv < 0) {
        G0B1_DAC1->CR &= ~(1u << 16);
    } else {
        G0B1_DAC1->CR |= (1u << 16);
        G0B1_DAC1->DHR12R2 = mv_to_dac12((uint32_t)mv, port->vdda_mv);
    }
    return FASTCHG_OK;
}

static fastchg_err_t g0b1_dpdm_read_mv(void *ctx, uint32_t *dp_mv, uint32_t *dm_mv) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    uint32_t vdda;
    if (!port) {
        return FASTCHG_ERR_INVALID_ARG;
    }
    vdda = (port->vdda_mv > 0u) ? port->vdda_mv : 3300u;
    if (dp_mv) { *dp_mv = ((uint32_t)port->adc_dma_buf[2] * vdda) / 4095u; }
    if (dm_mv) { *dm_mv = ((uint32_t)port->adc_dma_buf[3] * vdda) / 4095u; }
    return FASTCHG_OK;
}

static fastchg_err_t g0b1_dpdm_set_comp_thresh(void *ctx, uint32_t mv) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    if (!port) {
        return FASTCHG_ERR_INVALID_ARG;
    }
    G0B1_RCC->APBENR1 |= (1u << 29); /* DAC1EN */
    G0B1_RCC->APBENR2 |= (1u << 0);  /* SYSCFG/COMP */
    (void)G0B1_RCC->APBENR2;
    /* Route DAC1_OUT1 internally to COMP1/2 only (MODE1=011b) so PA4 (D+) is not externally driven */
    G0B1_DAC1->CR &= ~(1u << 0);
    G0B1_DAC1->MCR = (G0B1_DAC1->MCR & ~7u) | 3u;
    G0B1_DAC1->CR |= (1u << 0);
    G0B1_DAC1->DHR12R1 = mv_to_dac12(mv, port->vdda_mv);
    /* Configure PA1 (COMP1_INP) and PA3 (COMP2_INP) as Analog (MODER=11b, PUPDR=00b) */
    G0B1_RCC->IOPENR |= (1u << 0);
    (void)G0B1_RCC->IOPENR;
    G0B1_GPIOA->MODER |= ((3u << 2) | (3u << 6));
    G0B1_GPIOA->PUPDR &= ~((3u << 2) | (3u << 6));
    /* RM0444 §17.6.1: INPSEL[1:0] is bits [9:8] -> 10b = PA1/PA3; INMSEL[3:0] bits [7:4] = 4 (DAC1_OUT1); EN=1 */
    G0B1_COMP->CSR1 = (2u << 8) | (4u << 4) | 1u;
    G0B1_COMP->CSR2 = (2u << 8) | (4u << 4) | 1u;
    return FASTCHG_OK;
}

/* Non-blocking TIM3 One-Pulse Mode ISR: restores QC3.0/3+ continuous baseline on UIF */
void fastchg_g0b1_tim3_isr(fastchg_g0b1_port_t *port) {
    if (!port) {
        return;
    }
    if ((G0B1_TIM3->SR & 1u) != 0u) {
        G0B1_TIM3->SR = 0u;
        G0B1_TIM3->DIER &= ~1u;
        G0B1_TIM3->CR1 = 0u; /* Clear sticky OPM bit */
        if (port->qc_pulse_active) {
            if (port->qc_pulse_is_dp) {
                G0B1_DAC1->DHR12R1 = mv_to_dac12(600u, port->vdda_mv);
            } else {
                G0B1_DAC1->DHR12R2 = mv_to_dac12(3300u, port->vdda_mv);
            }
            port->qc_pulse_active = false;
        }
    }
}

static fastchg_err_t g0b1_dpdm_qc_pulse(void *ctx, bool is_dp, uint16_t pulse_us) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    if (!port) {
        return FASTCHG_ERR_INVALID_ARG;
    }
    /* Non-blocking reap in case TIM3_IRQHandler is not wired */
    if (port->qc_pulse_active) {
        if ((G0B1_TIM3->SR & 1u) != 0u) {
            fastchg_g0b1_tim3_isr(port);
        } else {
            return FASTCHG_ERR_BUSY;
        }
    }
    G0B1_RCC->APBENR1 |= (1u << 29) | (1u << 1); /* DAC1EN | TIM3EN */
    (void)G0B1_RCC->APBENR1;
    if ((G0B1_DAC1->MCR & 7u) != 0u) {
        G0B1_DAC1->CR &= ~(1u << 0);
        G0B1_DAC1->MCR &= ~7u;
    }
    G0B1_DAC1->CR |= (1u << 0) | (1u << 16);

    /* Configure TIM3 One-Pulse Mode (non-blocking: returns immediately, completes in TIM3 ISR) */
    G0B1_TIM3->CR1 &= ~1u;
    G0B1_TIM3->PSC = g0b1_tim3_1us_psc(port);
    G0B1_TIM3->ARR = (pulse_us > 0u) ? pulse_us : 1u;
    G0B1_TIM3->EGR = 1u;  /* Latch PSC/ARR immediately */
    G0B1_TIM3->SR = 0u;   /* Clear UIF set by UG */
    port->qc_pulse_is_dp = is_dp;
    port->qc_pulse_active = true;
    if (is_dp) {
        G0B1_DAC1->DHR12R1 = mv_to_dac12(3300u, port->vdda_mv);
    } else {
        G0B1_DAC1->DHR12R2 = mv_to_dac12(600u, port->vdda_mv);
    }
    G0B1_TIM3->DIER |= 1u;          /* UIE: fire fastchg_g0b1_tim3_isr() on pulse end */
    G0B1_TIM3->CR1 = (1u << 3) | 1u; /* OPM | CEN */
#ifdef FASTCHG_STM32G0B1_SIM_MMIO
    /* Simulation completes OPM immediately */
    G0B1_TIM3->SR = 1u;
    fastchg_g0b1_tim3_isr(port);
#endif
    return FASTCHG_OK;
}

static void g0b1_usart3_arm_rx_dma(fastchg_g0b1_port_t *port, uint16_t cap) {
    g0b1_dma_ch_t *ch = &G0B1_DMA1->CH[1]; /* DMA1_Ch2 <- USART3_RX */
    G0B1_USART3->CR1 &= ~(1u << 2); /* Disable RE while re-arming RX DMA */
    ch->CCR &= ~1u;
    G0B1_DMA1->IFCR = (0xFu << 4);
    G0B1_USART3->ICR = 0x1Fu;       /* Clear PE/FE/NE/ORE/IDLE */
    G0B1_USART3->RQR = (1u << 3);   /* RXFRQ */
    ch->CPAR = (uint32_t)(uintptr_t)&G0B1_USART3->RDR;
    ch->CMAR = (uint32_t)(uintptr_t)port->uart_rx_dma_buf;
    ch->CNDTR = cap;
    ch->CCR = (1u << 7) | 1u;
    G0B1_USART3->CR1 |= (1u << 2) | (port->uart_async_mode ? (1u << 4) : 0u); /* RE (+ IDLEIE if async) */
}

/* Non-blocking USART3 ISR for async UFCS DMA TX-complete (TC) and RX-frame-end (IDLE) */
void fastchg_g0b1_usart3_isr(fastchg_g0b1_port_t *port) {
    uint32_t isr;
    if (!port) {
        return;
    }
    isr = G0B1_USART3->ISR;
    if (port->uart_tx_busy && (isr & (1u << 6)) != 0u) { /* TC */
        G0B1_DMA1->CH[2].CCR &= ~1u;
        G0B1_USART3->ICR = (1u << 6);
        G0B1_USART3->CR1 &= ~((1u << 3) | (1u << 6)); /* Disable TE & TCIE */
        port->uart_tx_busy = false;
        if (port->uart_async_mode) {
            port->uart_rx_ready = false;
            port->uart_rx_len = 0u;
            g0b1_usart3_arm_rx_dma(port, (uint16_t)sizeof(port->uart_rx_dma_buf));
        }
    }
    else if (((G0B1_USART3->CR1 & (1u << 4)) != 0u) && ((isr & (1u << 4)) != 0u)) { /* IDLE */
        g0b1_dma_ch_t *ch = &G0B1_DMA1->CH[1];
        uint16_t cap = (uint16_t)sizeof(port->uart_rx_dma_buf);
        uint16_t rem;
        G0B1_USART3->ICR = (1u << 4);
        G0B1_USART3->CR1 &= ~((1u << 2) | (1u << 4)); /* Disable RE & IDLEIE */
        ch->CCR &= ~1u;
        rem = (uint16_t)ch->CNDTR;
        port->uart_rx_len = (rem <= cap) ? (uint16_t)(cap - rem) : 0u;
        port->uart_rx_ready = true;
    }
}

static fastchg_err_t g0b1_dpdm_uart_tx(void *ctx, const uint8_t *buf, uint16_t len) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    g0b1_dma_ch_t *ch = &G0B1_DMA1->CH[2]; /* DMA1_Ch3 -> USART3_TX */
    fastchg_err_t rc = FASTCHG_OK;
    if (!port || !buf || len == 0u || len > sizeof(port->uart_tx_dma_buf)) {
        return FASTCHG_ERR_INVALID_ARG;
    }
    if (port->uart_tx_busy) {
        if ((G0B1_USART3->ISR & (1u << 6)) != 0u) {
            fastchg_g0b1_usart3_isr(port);
        } else {
            return FASTCHG_ERR_BUSY;
        }
    }
    memcpy(port->uart_tx_dma_buf, buf, len);
    {
        uint32_t irq_state = g0b1_dpdm_irq_save();
        port->uart_tx_busy = true;
        /* Half-duplex TX: disable RE/IDLEIE/TCIE, enable TE, clear TCCF, arm DMA, THEN enable TCIE */
        G0B1_USART3->CR1 = (G0B1_USART3->CR1 & ~((1u << 2) | (1u << 4) | (1u << 6))) | (1u << 3);
        G0B1_USART3->ICR = (1u << 6); /* Clear TCCF before arming DMA/TCIE */
        ch->CCR &= ~1u;
        G0B1_DMA1->IFCR = (0xFu << 8); /* Clear Ch3 flags */
        ch->CPAR = (uint32_t)(uintptr_t)&G0B1_USART3->TDR;
        ch->CMAR = (uint32_t)(uintptr_t)port->uart_tx_dma_buf;
        ch->CNDTR = len;
        ch->CCR = (1u << 4) | (1u << 7) | 1u;
        if (port->uart_async_mode) {
            G0B1_USART3->CR1 |= (1u << 6); /* Enable TCIE only after TCCF cleared & DMA armed */
        }
        g0b1_dpdm_irq_restore(irq_state);
    }
    if (port->uart_async_mode) {
        return FASTCHG_OK; /* Zero-wait async DMA TX */
    }
#ifndef FASTCHG_STM32G0B1_SIM_MMIO
    {
        uint32_t guard = G0B1_POLL_GUARD_MAX;
        while ((G0B1_USART3->ISR & (1u << 6)) == 0u && --guard > 0u) {} /* Wait TC */
        if (guard == 0u) {
            rc = FASTCHG_ERR_TIMEOUT;
        }
        ch->CCR &= ~1u;
        G0B1_USART3->CR1 &= ~(1u << 3); /* Disable TE; enable RE in uart_rx after DMA arm */
        port->uart_tx_busy = false;
    }
#else
    port->uart_tx_busy = false;
#endif
    return rc;
}

static fastchg_err_t g0b1_dpdm_uart_rx(void *ctx, uint8_t *buf, uint16_t max_len, uint16_t *out_len) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    g0b1_dma_ch_t *ch = &G0B1_DMA1->CH[1]; /* DMA1_Ch2 <- USART3_RX */
    uint16_t cap, got;
    if (!port || !buf || max_len == 0u || !out_len) {
        return FASTCHG_ERR_INVALID_ARG;
    }
    cap = (max_len > sizeof(port->uart_rx_dma_buf)) ? (uint16_t)sizeof(port->uart_rx_dma_buf) : max_len;
    if (port->uart_async_mode) {
        /* Zero-wait async RX: check, copy, clear & re-arm atomically under IRQ lock */
        uint32_t irq_state = g0b1_dpdm_irq_save();
        if (!port->uart_rx_ready) {
            g0b1_dpdm_irq_restore(irq_state);
            *out_len = 0u;
            return FASTCHG_ERR_BUSY;
        }
        got = (port->uart_rx_len > cap) ? cap : port->uart_rx_len;
        if (got > 0u) {
            memcpy(buf, port->uart_rx_dma_buf, got);
        }
        *out_len = got;
        port->uart_rx_ready = false;
        port->uart_rx_len = 0u;
        if (!port->uart_tx_busy) {
            g0b1_usart3_arm_rx_dma(port, (uint16_t)sizeof(port->uart_rx_dma_buf));
        }
        g0b1_dpdm_irq_restore(irq_state);
        return FASTCHG_OK;
    }
    g0b1_usart3_arm_rx_dma(port, cap);
#ifndef FASTCHG_STM32G0B1_SIM_MMIO
    {
        bool tim2_en = ((G0B1_TIM2->CR1 & 1u) != 0u);
        uint32_t t0 = G0B1_TIM2->CNT;
        uint32_t to_ms = (port->uart_rx_timeout_ms > 0u) ? port->uart_rx_timeout_ms : 5u;
        uint32_t guard = G0B1_POLL_GUARD_MAX;
        while ((G0B1_USART3->ISR & (1u << 4)) == 0u &&
               (!tim2_en || (G0B1_TIM2->CNT - t0) < to_ms) && --guard > 0u) {}
    }
#endif
    G0B1_USART3->CR1 &= ~(1u << 2); /* Disable RE after RX window */
    ch->CCR &= ~1u; /* Stop DMA before copying so DMA never writes after return */
    got = (uint16_t)(cap - (uint16_t)ch->CNDTR);
    if (got > 0u) {
        memcpy(buf, port->uart_rx_dma_buf, got);
    }
    *out_len = got;
    return FASTCHG_OK;
}

static fastchg_err_t g0b1_dpdm_onewire(void *ctx, const uint8_t *tx, uint16_t tx_len,
                                       uint8_t *rx, uint16_t max_rx, uint16_t *out_rx, uint16_t ui_us) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    if (!tx || !rx || !out_rx || ui_us == 0u) {
        return FASTCHG_ERR_INVALID_ARG;
    }
    if (port && port->onewire_cb) {
        return port->onewire_cb(port->board_ctx, tx, tx_len, rx, max_rx, out_rx, ui_us);
    }
#ifndef FASTCHG_STM32G0B1_SIM_MMIO
    {
        /* Bare-metal PA5 (D-) open-drain 1-Wire timed by TIM3 1 us hardware counter */
        uint16_t i;
        uint8_t bit;
        G0B1_RCC->IOPENR  |= (1u << 0); /* GPIOA */
        G0B1_RCC->APBENR1 |= (1u << 1); /* TIM3 */
        (void)G0B1_RCC->APBENR1;
        g0b1_tim3_cancel_qc_pulse(port);
        G0B1_TIM3->PSC = g0b1_tim3_1us_psc(port);
        G0B1_TIM3->ARR = 0xFFFFu;
        G0B1_TIM3->EGR = 1u;
        G0B1_TIM3->SR = 0u;
        G0B1_TIM3->CR1 = 1u;
        /* PA5 open-drain GPIO output (idle high via pull-up) */
        G0B1_GPIOA->BSRR = (1u << 5);
        G0B1_GPIOA->OTYPER |= (1u << 5);
        G0B1_GPIOA->MODER = (G0B1_GPIOA->MODER & ~(3u << 10)) | (1u << 10);
        for (i = 0u; i < tx_len; ++i) {
            uint8_t b = tx[i];
            for (bit = 0u; bit < 8u; ++bit) {
                if (((b >> bit) & 1u) != 0u) {
                    G0B1_GPIOA->BSRR = (1u << 5);
                } else {
                    G0B1_GPIOA->BSRR = (1u << (5u + 16u));
                }
                g0b1_tim3_delay_us(ui_us);
            }
        }
        /* Release PA5 high (open-drain) and sample response bytes at mid-bit */
        G0B1_GPIOA->BSRR = (1u << 5);
        for (i = 0u; i < max_rx; ++i) {
            uint8_t val = 0u;
            for (bit = 0u; bit < 8u; ++bit) {
                g0b1_tim3_delay_us((uint16_t)(ui_us / 2u));
                if ((G0B1_GPIOA->IDR & (1u << 5)) != 0u) {
                    val |= (uint8_t)(1u << bit);
                }
                g0b1_tim3_delay_us((uint16_t)(ui_us - (ui_us / 2u)));
            }
            rx[i] = val;
        }
        *out_rx = max_rx;
        g0b1_gpioa_dpdm_analog();
        return FASTCHG_OK;
    }
#else
    {
        uint16_t i;
        G0B1_TIM3->PSC = g0b1_tim3_1us_psc(port);
        G0B1_TIM3->ARR = ui_us;
        G0B1_TIM3->EGR = 1u;
        for (i = 0u; i < tx_len; ++i) {
            G0B1_TIM3->CCR1 = (uint32_t)tx[i];
        }
        *out_rx = (max_rx > 0u) ? 1u : 0u;
        if (max_rx > 0u) {
            rx[0] = (uint8_t)((G0B1_COMP->CSR1 >> 30) & 1u);
        }
        return FASTCHG_OK;
    }
#endif
}

static fastchg_err_t g0b1_dpdm_vooc_xfer(void *ctx, uint16_t tx_word, uint8_t bits, uint16_t *rx_word) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    if (!rx_word || bits == 0u || bits > 16u) {
        return FASTCHG_ERR_INVALID_ARG;
    }
    if (port && port->vooc_cb) {
        return port->vooc_cb(port->board_ctx, tx_word, bits, rx_word);
    }
#ifndef FASTCHG_STM32G0B1_SIM_MMIO
    {
        /* Bare-metal synchronous 2-wire transfer: PA4 (D+ CLK) + PA5 (D- DATA), 100 us half-bit */
        uint8_t i;
        uint16_t rx = 0u;
        G0B1_RCC->IOPENR  |= (1u << 0); /* GPIOA */
        G0B1_RCC->APBENR1 |= (1u << 1); /* TIM3 */
        (void)G0B1_RCC->APBENR1;
        g0b1_tim3_cancel_qc_pulse(port);
        G0B1_TIM3->PSC = g0b1_tim3_1us_psc(port);
        G0B1_TIM3->ARR = 0xFFFFu;
        G0B1_TIM3->EGR = 1u;
        G0B1_TIM3->SR = 0u;
        G0B1_TIM3->CR1 = 1u;
        /* PA4 push-pull CLK, PA5 open-drain DATA */
        G0B1_GPIOA->BSRR = (1u << 4) | (1u << 5);
        G0B1_GPIOA->OTYPER = (G0B1_GPIOA->OTYPER & ~(1u << 4)) | (1u << 5);
        G0B1_GPIOA->MODER = (G0B1_GPIOA->MODER & ~G0B1_GPIOA_DPDM_MODER_MASK) | (1u << 8) | (1u << 10);
        for (i = 0u; i < bits; ++i) {
            uint8_t shift = (uint8_t)(bits - 1u - i);
            G0B1_GPIOA->BSRR = (1u << (4u + 16u)); /* CLK low */
            if (((tx_word >> shift) & 1u) != 0u) {
                G0B1_GPIOA->BSRR = (1u << 5);
            } else {
                G0B1_GPIOA->BSRR = (1u << (5u + 16u));
            }
            g0b1_tim3_delay_us(100u);
            G0B1_GPIOA->BSRR = (1u << 4); /* CLK high -> sample DATA */
            g0b1_tim3_delay_us(50u);
            if ((G0B1_GPIOA->IDR & (1u << 5)) != 0u) {
                rx |= (uint16_t)(1u << shift);
            }
            g0b1_tim3_delay_us(50u);
        }
        *rx_word = rx;
        g0b1_gpioa_dpdm_analog();
        return FASTCHG_OK;
    }
#else
    G0B1_TIM3->CCR1 = tx_word;
    *rx_word = (uint16_t)(G0B1_TIM3->CCR2 & 0xFFFFu);
    return FASTCHG_OK;
#endif
}

static bool g0b1_usb_sof_detected(void *ctx) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    if (port && port->usb_sof_cb) {
        return port->usb_sof_cb(port->board_ctx);
    }
    /* Check STM32G0B1 USB_DRD_FS SOF flag / advancing frame number when USB clock is enabled */
    if ((G0B1_RCC->APBENR1 & (1u << 13)) != 0u) {
        uint16_t fn = (uint16_t)(G0B1_USB->FNR & 0x07FFu);
        bool sof = ((G0B1_USB->ISTR & (1u << 9)) != 0u);
        if (port && fn != port->last_usb_fn) {
            port->last_usb_fn = fn;
            sof = true;
        }
        return sof;
    }
    return false;
}

/* 1 ms timebase from TIM2 (32-bit unsigned ms wrap over 49.7 days; now_us is 1 ms granularity) */
static uint32_t g0b1_now_us(void *ctx) {
    (void)ctx;
    return G0B1_TIM2->CNT * 1000u;
}

static uint32_t g0b1_now_ms(void *ctx) {
    (void)ctx;
    return G0B1_TIM2->CNT;
}

void fastchg_g0b1_bind_dpdm(fastchg_g0b1_port_t *port, uint32_t vdda_mv,
                            fastchg_dpdm_hal_t *out_dpdm, fastchg_mux_ops_t *out_mux) {
    if (!port) {
        return;
    }
    port->vdda_mv = (vdda_mv > 0u) ? vdda_mv : 3300u;
    if (out_dpdm) {
        out_dpdm->set_mode = g0b1_dpdm_set_mode;
        out_dpdm->set_dp_mv = g0b1_dpdm_set_dp_mv;
        out_dpdm->set_dm_mv = g0b1_dpdm_set_dm_mv;
        out_dpdm->read_dpdm_mv = g0b1_dpdm_read_mv;
        out_dpdm->set_comp_thresh_mv = g0b1_dpdm_set_comp_thresh;
        out_dpdm->qc_pulse = g0b1_dpdm_qc_pulse;
        out_dpdm->uart_tx = g0b1_dpdm_uart_tx;
        out_dpdm->uart_rx = g0b1_dpdm_uart_rx;
        out_dpdm->onewire_xfer = g0b1_dpdm_onewire;
        out_dpdm->vooc_xfer_word = g0b1_dpdm_vooc_xfer;
        out_dpdm->usb_sof_detected = g0b1_usb_sof_detected;
        out_dpdm->ctx = port;
    }
    if (out_mux) {
        out_mux->set_channel = g0b1_mux_set;
        out_mux->get_channel = g0b1_mux_get;
        out_mux->ctx = port;
    }
}

void fastchg_g0b1_bind_time(fastchg_g0b1_port_t *port, fastchg_time_ops_t *out_time) {
    if (!out_time) {
        return;
    }
    G0B1_RCC->APBENR1 |= (1u << 0); /* TIM2EN */
    (void)G0B1_RCC->APBENR1;
    G0B1_TIM2->PSC = g0b1_tim2_1ms_psc(port); /* 1 kHz = 1 ms tick derived from sysclk_hz */
    G0B1_TIM2->ARR = 0xFFFFFFFFu;
    G0B1_TIM2->EGR = 1u;            /* Latch PSC immediately */
    G0B1_TIM2->SR = 0u;
    G0B1_TIM2->CR1 |= 1u;
    out_time->now_ms = g0b1_now_ms;
    out_time->now_us = g0b1_now_us;
    out_time->ctx = port;
}
