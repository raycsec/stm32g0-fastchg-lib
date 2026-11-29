#include <string.h>
#include "fastchg_port_g0b1.h"
#include "stm32g0b1_regs.h"

#ifdef FASTCHG_STM32G0B1_SIM_MMIO
g0b1_sim_mmio_t g_fastchg_g0b1_mmio;
#endif

#if FASTCHG_ENABLE_PD

#if !defined(FASTCHG_STM32G0B1_SIM_MMIO) && (defined(__ARM_ARCH) || defined(__arm__))
static inline uint32_t g0b1_irq_save(void) {
    uint32_t primask;
    __asm volatile ("mrs %0, primask\n cpsid i" : "=r"(primask) :: "memory");
    return primask;
}
static inline void g0b1_irq_restore(uint32_t primask) {
    if ((primask & 1u) == 0u) {
        __asm volatile ("cpsie i" ::: "memory");
    }
}
#else
static uint32_t g0b1_irq_save(void) { return 0u; }
static void g0b1_irq_restore(uint32_t primask) { (void)primask; }
#endif

static inline g0b1_ucpd_t *g0b1_port_ucpd(const fastchg_g0b1_port_t *port) {
    return (port && port->ucpd_inst == 2u) ? G0B1_UCPD2 : G0B1_UCPD1;
}

static inline uint8_t g0b1_rx_dma_idx(const fastchg_g0b1_port_t *port) {
    if (port && port->ucpd_rx_dma_idx < 7u) {
        return port->ucpd_rx_dma_idx;
    }
    return (port && port->ucpd_inst == 2u) ? 5u : 3u;
}

static inline uint8_t g0b1_tx_dma_idx(const fastchg_g0b1_port_t *port) {
    if (port && port->ucpd_tx_dma_idx < 7u) {
        return port->ucpd_tx_dma_idx;
    }
    return (port && port->ucpd_inst == 2u) ? 6u : 4u;
}

static void g0b1_dmamux_route_safe(uint8_t dma1_ch_idx, uint8_t req_id) {
    /* ES0548 §2.5.4: disable DMA channel and clear DMAREQ_ID before programming new route */
    G0B1_DMA1->CH[dma1_ch_idx].CCR &= ~1u;
    G0B1_DMAMUX1->CCR[dma1_ch_idx] = 0u;
    G0B1_DMAMUX1->CCR[dma1_ch_idx] = (uint32_t)(req_id & 0x7Fu);
}

static void g0b1_arm_rx_dma(fastchg_g0b1_port_t *port) {
    g0b1_ucpd_t *ucpd = g0b1_port_ucpd(port);
    uint8_t rx_idx = g0b1_rx_dma_idx(port);
    g0b1_dma_ch_t *ch = &G0B1_DMA1->CH[rx_idx];
    ch->CCR &= ~1u;
    G0B1_DMA1->IFCR = (0xFu << ((uint32_t)rx_idx * 4u));
    ch->CPAR = (uint32_t)(uintptr_t)&ucpd->RXDR;
    ch->CMAR = (uint32_t)(uintptr_t)port->rx_dma_buf;
    ch->CNDTR = FASTCHG_PD_MAX_RAW_LEN;
    /* MINC=1, PSIZE=8b, MSIZE=8b, PL=High, EN=1 */
    ch->CCR = (1u << 7) | (2u << 12) | 1u;
}

static void g0b1_start_tx_dma_locked(fastchg_g0b1_port_t *port, fastchg_sop_t sop, const uint8_t *buf, uint16_t len) {
    g0b1_ucpd_t *ucpd = g0b1_port_ucpd(port);
    uint8_t tx_idx = g0b1_tx_dma_idx(port);
    g0b1_dma_ch_t *ch = &G0B1_DMA1->CH[tx_idx];
    uint32_t ord = G0B1_UCPD_ORDSET_SOP;
    if (sop == FASTCHG_SOP_PRIME) {
        ord = G0B1_UCPD_ORDSET_SOP1;
    } else if (sop == FASTCHG_SOP_DPRIME) {
        ord = G0B1_UCPD_ORDSET_SOP2;
    }
    port->tx_busy = true;
    memcpy(port->tx_dma_buf, buf, len);
    /* Configure high-priority DMA TX to prevent ES0548 §2.17.1 TXUND */
    ch->CCR &= ~1u;
    G0B1_DMA1->IFCR = (0xFu << ((uint32_t)tx_idx * 4u));
    ch->CPAR = (uint32_t)(uintptr_t)&ucpd->TXDR;
    ch->CMAR = (uint32_t)(uintptr_t)port->tx_dma_buf;
    ch->CNDTR = len;
    /* DIR=1 (Mem->Periph), MINC=1, PL=VeryHigh (3<<12), EN=1 */
    ch->CCR = (1u << 4) | (1u << 7) | (3u << 12) | 1u;
    ucpd->TX_ORDSETR = ord;
    ucpd->TX_PAYSZR = len;
    /* TXMODE=00b (normal SOP packet) | TXSEND */
    ucpd->CR = (ucpd->CR & ~3u) | G0B1_UCPD_CR_TXSEND;
}

#ifndef FASTCHG_STM32G0B1_SIM_MMIO
/* Non-blocking single-check reap of an already-finished prior TX (0 spin-wait) */
static void g0b1_try_reap_tx_done(fastchg_g0b1_port_t *port) {
    g0b1_ucpd_t *ucpd = g0b1_port_ucpd(port);
    uint8_t tx_idx = g0b1_tx_dma_idx(port);
    const uint32_t tx_done_mask = G0B1_UCPD_SR_TXMSGSENT | G0B1_UCPD_SR_TXMSGDISC |
                                  G0B1_UCPD_SR_TXMSGABT | G0B1_UCPD_SR_TXUND;
    uint32_t sr_now = ucpd->SR;
    if ((sr_now & tx_done_mask) == 0u) {
        return;
    }
    if ((sr_now & G0B1_UCPD_SR_TXUND) != 0u) {
        /* Preserve ES0548 §2.17.1 TXUND recovery and flush stale pending slot */
        G0B1_DMA1->CH[tx_idx].CCR &= ~1u;
        ucpd->ICR = G0B1_UCPD_SR_TXUND;
        ucpd->CFG1 &= ~G0B1_UCPD_CFG1_UCPDEN;
        ucpd->CFG1 |= G0B1_UCPD_CFG1_UCPDEN;
        g0b1_arm_rx_dma(port);
        port->pending_tx_valid = false;
        port->pending_bist_enter = false;
        port->tx_busy = false;
    } else if ((sr_now & G0B1_UCPD_SR_TXMSGSENT) != 0u) {
        ucpd->ICR = G0B1_UCPD_SR_TXMSGSENT;
        /* Preserve FIFO ordering: launch queued pending frame/BIST before freeing tx_busy */
        if (port->pending_tx_valid) {
            port->pending_tx_valid = false;
            g0b1_start_tx_dma_locked(port, port->pending_tx_sop, port->pending_tx_buf, port->pending_tx_len);
        } else if (port->pending_bist_enter) {
            port->pending_bist_enter = false;
            G0B1_DMA1->CH[tx_idx].CCR &= ~1u;
            port->tx_busy = true;
            ucpd->CR = (ucpd->CR & ~3u) | 2u | G0B1_UCPD_CR_TXSEND;
        } else {
            port->tx_busy = false;
        }
    } else {
        G0B1_DMA1->CH[tx_idx].CCR &= ~1u;
        ucpd->ICR = (sr_now & (G0B1_UCPD_SR_TXMSGABT | G0B1_UCPD_SR_TXMSGDISC));
        port->pending_tx_valid = false;
        port->pending_bist_enter = false;
        port->tx_busy = false;
    }
}
#endif

static fastchg_err_t g0b1_ucpd_init(void *ctx) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    g0b1_ucpd_t *ucpd;
    uint8_t rx_idx, tx_idx;
    bool is_ucpd2;
    if (!port) {
        return FASTCHG_ERR_INVALID_ARG;
    }
    is_ucpd2 = (port->ucpd_inst == 2u);
    ucpd = g0b1_port_ucpd(port);
    rx_idx = g0b1_rx_dma_idx(port);
    tx_idx = g0b1_tx_dma_idx(port);
    port->tx_busy = false;
    port->tx_draining = false;
    port->pending_tx_valid = false;
    port->pending_bist_enter = false;

    /* Enable RCC clocks: DMA1, GPIO, SYSCFG, UCPD1/UCPD2 + readback barrier */
    G0B1_RCC->AHBENR  |= (1u << 0); /* DMA1EN */
    G0B1_RCC->APBENR2 |= (1u << 0); /* SYSCFGEN */
    if (is_ucpd2) {
        G0B1_RCC->IOPENR  |= (1u << 3);  /* GPIOD */
        G0B1_RCC->APBENR1 |= (1u << 26); /* UCPD2EN */
        (void)G0B1_RCC->APBENR1;
        /* Configure PD0 (UCPD2_CC1) and PD2 (UCPD2_CC2) as Analog (MODER=11b, PUPDR=00b) */
        G0B1_GPIOD->MODER |= (3u << (0u * 2u)) | (3u << (2u * 2u));
        G0B1_GPIOD->PUPDR &= ~((3u << (0u * 2u)) | (3u << (2u * 2u)));
    } else {
        G0B1_RCC->IOPENR  |= (1u << 0) | (1u << 1); /* GPIOA/B */
        G0B1_RCC->APBENR1 |= (1u << 25);            /* UCPD1EN */
        (void)G0B1_RCC->APBENR1;
        /* Configure PA8 (UCPD1_CC1) and PB15 (UCPD1_CC2) as Analog (MODER=11b, PUPDR=00b) */
        G0B1_GPIOA->MODER |= (3u << (8u * 2u));
        G0B1_GPIOA->PUPDR &= ~(3u << (8u * 2u));
        G0B1_GPIOB->MODER |= (3u << (15u * 2u));
        G0B1_GPIOB->PUPDR &= ~(3u << (15u * 2u));
    }

    /* Disable UCPD before CFG1 setup */
    ucpd->CFG1 &= ~G0B1_UCPD_CFG1_UCPDEN;

    /* HSI16 (16 MHz): PSC=0, HBITCLKDIV=26 (~592.6 kHz half-bit), TRANSWIN=7, IFRGAP=15 */
    ucpd->CFG1 = (26u << 0) | (15u << 6) | (7u << 11) | (0u << 17) |
                 (0x01Fu << 20) | /* RXORDSETEN: SOP/SOP'/SOP''/HRST/CRST */
                 G0B1_UCPD_CFG1_RXDMAEN | G0B1_UCPD_CFG1_TXDMAEN;

    /* Route DMAMUX1 channels for UCPD RX & TX */
    g0b1_dmamux_route_safe(rx_idx, is_ucpd2 ? G0B1_DMAMUX_REQ_UCPD2_RX : G0B1_DMAMUX_REQ_UCPD1_RX);
    g0b1_dmamux_route_safe(tx_idx, is_ucpd2 ? G0B1_DMAMUX_REQ_UCPD2_TX : G0B1_DMAMUX_REQ_UCPD1_TX);
    g0b1_arm_rx_dma(port);

    /* Enable UCPD and interrupts (including TXMSGDISC & RXOVR) */
    ucpd->CFG1 |= G0B1_UCPD_CFG1_UCPDEN;
    ucpd->IMR = G0B1_UCPD_SR_TXMSGDISC | G0B1_UCPD_SR_TXMSGSENT |
                G0B1_UCPD_SR_TXMSGABT | G0B1_UCPD_SR_TXUND |
                G0B1_UCPD_SR_RXHRSTDET | G0B1_UCPD_SR_RXOVR |
                G0B1_UCPD_SR_RXMSGEND | G0B1_UCPD_SR_FRSEVT |
                (1u << 14) | (1u << 15); /* TYPECEVT1 | TYPECEVT2 for STOP wakeup */

    /* Default to Sink Rd + release dead-battery pull-downs via SYSCFG strobe (RM0444 §36.4.4) */
    ucpd->CR = G0B1_UCPD_CR_ANAMODE | (3u << 10) | G0B1_UCPD_CR_FRSRXEN;
    G0B1_SYSCFG->CFGR1 |= is_ucpd2 ? G0B1_SYSCFG_CFGR1_UCPD2_STROBE : G0B1_SYSCFG_CFGR1_UCPD1_STROBE;
    return FASTCHG_OK;
}

static fastchg_err_t g0b1_ucpd_set_cc_term(void *ctx, fastchg_cc_term_t term) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    g0b1_ucpd_t *ucpd = g0b1_port_ucpd(port);
    uint32_t irq_state = g0b1_irq_save();
    uint32_t cr = ucpd->CR & ~(G0B1_UCPD_CR_ANAMODE | (3u << 7) | (3u << 10));
    switch (term) {
        case FASTCHG_CC_TERM_RD:      cr |= G0B1_UCPD_CR_ANAMODE | (3u << 10); break;
        case FASTCHG_CC_TERM_RP_DEF:  cr |= (1u << 7) | (3u << 10); break;
        case FASTCHG_CC_TERM_RP_1P5A: cr |= (2u << 7) | (3u << 10); break;
        case FASTCHG_CC_TERM_RP_3P0A: cr |= (3u << 7) | (3u << 10); break;
        default: break; /* OPEN */
    }
    ucpd->CR = cr;
    g0b1_irq_restore(irq_state);
    return FASTCHG_OK;
}

static fastchg_err_t g0b1_ucpd_select_cc(void *ctx, fastchg_cc_pin_t pin) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    g0b1_ucpd_t *ucpd = g0b1_port_ucpd(port);
    uint32_t irq_state = g0b1_irq_save();
    if (pin == FASTCHG_CC2) {
        ucpd->CR |= G0B1_UCPD_CR_PHYCCSEL;
    } else {
        ucpd->CR &= ~G0B1_UCPD_CR_PHYCCSEL;
    }
    g0b1_irq_restore(irq_state);
    return FASTCHG_OK;
}

static fastchg_err_t g0b1_ucpd_get_cc(void *ctx, uint8_t *cc1, uint8_t *cc2) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    g0b1_ucpd_t *ucpd = g0b1_port_ucpd(port);
    uint32_t sr = ucpd->SR;
    if (cc1) { *cc1 = (uint8_t)((sr >> 16) & 3u); }
    if (cc2) { *cc2 = (uint8_t)((sr >> 18) & 3u); }
    return FASTCHG_OK;
}

static fastchg_err_t g0b1_ucpd_tx_packet(void *ctx, fastchg_sop_t sop, const uint8_t *buf, uint16_t len) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    if (!port || !buf || len < 2u || len > FASTCHG_PD_MAX_RAW_LEN) {
        return FASTCHG_ERR_INVALID_ARG;
    }
#ifndef FASTCHG_STM32G0B1_SIM_MMIO
    {
        uint32_t irq_state = g0b1_irq_save();
        if (port->tx_busy) {
            /* Non-blocking single-check reap: never spin-wait */
            g0b1_try_reap_tx_done(port);
        }
        if (port->tx_busy) {
            /* Queue 1 follow-up frame (e.g. Request/Accept right after GoodCRC) for TXMSGSENT ISR launch */
            if (!port->pending_tx_valid) {
                port->pending_tx_sop = sop;
                port->pending_tx_len = len;
                memcpy(port->pending_tx_buf, buf, len);
                port->pending_tx_valid = true;
                g0b1_irq_restore(irq_state);
                return FASTCHG_OK;
            }
            g0b1_irq_restore(irq_state);
            return FASTCHG_ERR_BUSY;
        }
        g0b1_start_tx_dma_locked(port, sop, buf, len);
        g0b1_irq_restore(irq_state);
    }
#else
    g0b1_start_tx_dma_locked(port, sop, buf, len);
    port->tx_busy = false;
    (void)g0b1_irq_save; (void)g0b1_irq_restore;
#endif
    return FASTCHG_OK;
}

static fastchg_err_t g0b1_ucpd_tx_hard_reset(void *ctx) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    g0b1_ucpd_t *ucpd = g0b1_port_ucpd(port);
    uint8_t tx_idx = g0b1_tx_dma_idx(port);
    uint32_t irq_state = g0b1_irq_save();
    G0B1_DMA1->CH[tx_idx].CCR &= ~1u;
    if (port) { port->tx_busy = false; port->pending_tx_valid = false; port->pending_bist_enter = false; }
    ucpd->CR |= G0B1_UCPD_CR_TXHRST;
    g0b1_irq_restore(irq_state);
    return FASTCHG_OK;
}

static fastchg_err_t g0b1_ucpd_tx_cable_reset(void *ctx) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    g0b1_ucpd_t *ucpd = g0b1_port_ucpd(port);
    uint8_t tx_idx = g0b1_tx_dma_idx(port);
    uint32_t irq_state = g0b1_irq_save();
#ifndef FASTCHG_STM32G0B1_SIM_MMIO
    if (port && port->tx_busy) {
        g0b1_try_reap_tx_done(port);
        if (port->tx_busy) {
            g0b1_irq_restore(irq_state);
            return FASTCHG_ERR_BUSY;
        }
    }
    if (port) { port->tx_busy = true; }
#else
    (void)port;
#endif
    G0B1_DMA1->CH[tx_idx].CCR &= ~1u;
    ucpd->TX_ORDSETR = G0B1_UCPD_ORDSET_CABLE_RST;
    ucpd->TX_PAYSZR = 0u;
    /* TXMODE=01b (Cable Reset per RM0444 §36.7.3) | TXSEND */
    ucpd->CR = (ucpd->CR & ~3u) | 1u | G0B1_UCPD_CR_TXSEND;
    g0b1_irq_restore(irq_state);
    return FASTCHG_OK;
}

static fastchg_err_t g0b1_ucpd_tx_frs(void *ctx) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    g0b1_ucpd_t *ucpd = g0b1_port_ucpd(port);
    uint32_t irq_state = g0b1_irq_save();
    ucpd->CR |= G0B1_UCPD_CR_FRSTX;
    g0b1_irq_restore(irq_state);
    return FASTCHG_OK;
}

static fastchg_err_t g0b1_ucpd_enable_rx(void *ctx, bool en, bool sop_prime_en) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    g0b1_ucpd_t *ucpd = g0b1_port_ucpd(port);
    uint8_t tx_idx = g0b1_tx_dma_idx(port);
    uint32_t irq_state = g0b1_irq_save();
    if (en) {
        uint32_t want_mask = sop_prime_en ? (0x01Fu << 20) : (0x019u << 20);
        if ((ucpd->CFG1 & (0x01Fu << 20)) != want_mask) {
            /* RM0444 §36.7.1: CFG1 must only be modified while UCPDEN == 0 */
            uint32_t was_en = ucpd->CFG1 & G0B1_UCPD_CFG1_UCPDEN;
            G0B1_DMA1->CH[tx_idx].CCR &= ~1u;
            if (port) {
                port->tx_busy = false;
                port->pending_tx_valid = false;
                port->pending_bist_enter = false;
            }
            ucpd->CFG1 &= ~G0B1_UCPD_CFG1_UCPDEN;
            ucpd->CFG1 = (ucpd->CFG1 & ~(0x01Fu << 20)) | want_mask;
            ucpd->CFG1 |= was_en;
            if (port) {
                g0b1_arm_rx_dma(port);
            }
        }
        ucpd->CR |= G0B1_UCPD_CR_PHYRXEN;
    } else {
        ucpd->CR &= ~G0B1_UCPD_CR_PHYRXEN;
    }
    g0b1_irq_restore(irq_state);
    return FASTCHG_OK;
}

static fastchg_err_t g0b1_ucpd_bist(void *ctx, bool en) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    g0b1_ucpd_t *ucpd = g0b1_port_ucpd(port);
    uint8_t tx_idx = g0b1_tx_dma_idx(port);
    uint32_t irq_state = g0b1_irq_save();
    if (en) {
#ifndef FASTCHG_STM32G0B1_SIM_MMIO
        if (port && port->tx_busy) {
            g0b1_try_reap_tx_done(port);
            if (port->tx_busy) {
                /* Defer BIST Carrier Mode 2 entry until in-flight PD_DATA_BIST finishes in TXMSGSENT ISR */
                port->pending_bist_enter = true;
                g0b1_irq_restore(irq_state);
                return FASTCHG_OK;
            }
        }
#endif
        G0B1_DMA1->CH[tx_idx].CCR &= ~1u;
#ifndef FASTCHG_STM32G0B1_SIM_MMIO
        if (port) { port->tx_busy = true; }
#endif
        /* Single atomic write: TXMODE = 10b (BIST Carrier Mode 2) | TXSEND */
        ucpd->CR = (ucpd->CR & ~3u) | 2u | G0B1_UCPD_CR_TXSEND;
    } else {
        /* RM0444 §36.4.6: Toggle UCPDEN to reliably exit continuous BIST Carrier Mode 2 */
        G0B1_DMA1->CH[tx_idx].CCR &= ~1u;
        ucpd->CR &= ~(G0B1_UCPD_CR_TXSEND | 3u);
        ucpd->CFG1 &= ~G0B1_UCPD_CFG1_UCPDEN;
        ucpd->CFG1 |= G0B1_UCPD_CFG1_UCPDEN;
        if (port) {
            port->tx_busy = false;
            port->pending_tx_valid = false;
            port->pending_bist_enter = false;
            g0b1_arm_rx_dma(port);
        }
    }
    g0b1_irq_restore(irq_state);
    return FASTCHG_OK;
}

void fastchg_g0b1_ucpd_isr(fastchg_g0b1_port_t *port) {
    g0b1_ucpd_t *ucpd;
    uint8_t rx_idx, tx_idx;
    uint32_t sr;
    if (!port) {
        return;
    }
    ucpd = g0b1_port_ucpd(port);
    rx_idx = g0b1_rx_dma_idx(port);
    tx_idx = g0b1_tx_dma_idx(port);
    sr = ucpd->SR;

    /* ES0548 §2.17.1 workaround: recover UCPD TX state cleanly on TXUND & re-arm RX DMA */
    if ((sr & G0B1_UCPD_SR_TXUND) != 0u) {
        port->tx_busy = false;
        port->pending_tx_valid = false;
        port->pending_bist_enter = false;
        G0B1_DMA1->CH[tx_idx].CCR &= ~1u;
        ucpd->ICR = G0B1_UCPD_SR_TXUND;
        ucpd->CFG1 &= ~G0B1_UCPD_CFG1_UCPDEN;
        ucpd->CFG1 |= G0B1_UCPD_CFG1_UCPDEN;
        g0b1_arm_rx_dma(port);
        if (port->prl && !port->tx_draining) {
            pd_prl_on_phy_tx_done(port->prl, FASTCHG_ERR_HW_FAULT);
        }
        return; /* UCPDEN reset invalidated remaining SR/RX_PAYSZR snapshot */
    } else if ((sr & G0B1_UCPD_SR_TXMSGSENT) != 0u) {
        port->tx_busy = false;
        ucpd->ICR = G0B1_UCPD_SR_TXMSGSENT;
        if (port->pending_tx_valid) {
            port->pending_tx_valid = false;
            g0b1_start_tx_dma_locked(port, port->pending_tx_sop, port->pending_tx_buf, port->pending_tx_len);
        } else if (port->pending_bist_enter) {
            port->pending_bist_enter = false;
            G0B1_DMA1->CH[tx_idx].CCR &= ~1u;
            port->tx_busy = true;
            ucpd->CR = (ucpd->CR & ~3u) | 2u | G0B1_UCPD_CR_TXSEND;
        } else if (port->prl && !port->tx_draining) {
            pd_prl_on_phy_tx_done(port->prl, FASTCHG_OK);
        }
    } else if ((sr & (G0B1_UCPD_SR_TXMSGABT | G0B1_UCPD_SR_TXMSGDISC)) != 0u) {
        port->tx_busy = false;
        port->pending_tx_valid = false;
        port->pending_bist_enter = false;
        G0B1_DMA1->CH[tx_idx].CCR &= ~1u;
        ucpd->ICR = (sr & (G0B1_UCPD_SR_TXMSGABT | G0B1_UCPD_SR_TXMSGDISC));
        if (port->prl && !port->tx_draining) {
            pd_prl_on_phy_tx_done(port->prl, FASTCHG_ERR_BUSY);
        }
    }

    if ((sr & G0B1_UCPD_SR_RXOVR) != 0u) {
        ucpd->ICR = G0B1_UCPD_SR_RXOVR;
        g0b1_arm_rx_dma(port);
    }

    if ((sr & G0B1_UCPD_SR_RXHRSTDET) != 0u) {
        G0B1_DMA1->CH[tx_idx].CCR &= ~1u;
        port->tx_busy = false;
        port->pending_tx_valid = false;
        port->pending_bist_enter = false;
        ucpd->ICR = G0B1_UCPD_SR_RXHRSTDET;
        if (port->prl) {
            pd_prl_on_phy_hard_reset(port->prl);
        }
    }

    if ((sr & ((1u << 14) | (1u << 15))) != 0u) {
        ucpd->ICR = (sr & ((1u << 14) | (1u << 15)));
    }

    if ((sr & G0B1_UCPD_SR_FRSEVT) != 0u) {
        ucpd->ICR = G0B1_UCPD_SR_FRSEVT;
        if (port->typec) {
            pd_typec_on_frs_rx(port->typec);
        }
    }

    if ((sr & G0B1_UCPD_SR_RXMSGEND) != 0u) {
        uint16_t rx_len = (uint16_t)(ucpd->RX_PAYSZR & 0x3FFu);
        uint8_t ord = (uint8_t)(ucpd->RX_ORDSETR & 7u);
        bool err = ((sr & G0B1_UCPD_SR_RXERR) != 0u);
        G0B1_DMA1->CH[rx_idx].CCR &= ~1u; /* Freeze RX DMA before reading rx_dma_buf */
        ucpd->ICR = G0B1_UCPD_SR_RXMSGEND;
        /* Only SOP(0)/SOP'(1)/SOP''(2) carry PD packets; Cable Reset(5) is NOT a Port Hard Reset */
        if (!err && port->prl && ord <= 2u && rx_len <= FASTCHG_PD_MAX_RAW_LEN) {
            fastchg_sop_t sop = (ord == 1u) ? FASTCHG_SOP_PRIME :
                                (ord == 2u) ? FASTCHG_SOP_DPRIME : FASTCHG_SOP;
            pd_prl_on_phy_rx(port->prl, sop, port->rx_dma_buf, rx_len);
        }
        g0b1_arm_rx_dma(port);
    }
}

void fastchg_g0b1_ucpd1_isr(fastchg_g0b1_port_t *port) {
    fastchg_g0b1_ucpd_isr(port);
}

void fastchg_g0b1_bind_ucpd_ex(fastchg_g0b1_port_t *port, uint8_t ucpd_inst,
                               uint8_t rx_dma_idx, uint8_t tx_dma_idx,
                               pd_prl_t *prl, pd_typec_t *typec,
                               fastchg_ucpd_hal_t *out_hal) {
    if (!port || !out_hal) {
        return;
    }
    port->ucpd_inst = (ucpd_inst == 2u) ? 2u : 1u;
    port->ucpd_rx_dma_idx = (rx_dma_idx < 7u) ? rx_dma_idx : ((port->ucpd_inst == 2u) ? 5u : 3u);
    port->ucpd_tx_dma_idx = (tx_dma_idx < 7u) ? tx_dma_idx : ((port->ucpd_inst == 2u) ? 6u : 4u);
    port->prl = prl;
    port->typec = typec;
    port->tx_busy = false;
    port->tx_draining = false;
    port->pending_tx_valid = false;
    port->pending_bist_enter = false;
    out_hal->init = g0b1_ucpd_init;
    out_hal->set_cc_termination = g0b1_ucpd_set_cc_term;
    out_hal->select_cc_polarity = g0b1_ucpd_select_cc;
    out_hal->get_cc_state = g0b1_ucpd_get_cc;
    out_hal->tx_packet = g0b1_ucpd_tx_packet;
    out_hal->tx_hard_reset = g0b1_ucpd_tx_hard_reset;
    out_hal->tx_cable_reset = g0b1_ucpd_tx_cable_reset;
    out_hal->tx_frs_signal = g0b1_ucpd_tx_frs;
    out_hal->enable_rx = g0b1_ucpd_enable_rx;
    out_hal->set_bist_carrier = g0b1_ucpd_bist;
    out_hal->ctx = port;
}

void fastchg_g0b1_bind_ucpd(fastchg_g0b1_port_t *port, pd_prl_t *prl, pd_typec_t *typec,
                            fastchg_ucpd_hal_t *out_hal) {
    fastchg_g0b1_bind_ucpd_ex(port, 1u, 3u, 4u, prl, typec, out_hal);
}

#else
typedef int fastchg_pd_phy_g0b1_disabled_t;
#endif
