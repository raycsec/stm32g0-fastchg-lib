#include <string.h>
#include "fastchg_port_g0b1.h"
#include "stm32g0b1_regs.h"

#ifdef FASTCHG_STM32G0B1_SIM_MMIO
g0b1_sim_mmio_t g_fastchg_g0b1_mmio;
#endif

static void g0b1_dmamux_route_safe(uint8_t dma1_ch_idx, uint8_t req_id) {
    /* ES0548 §2.5.4: disable DMA channel and clear DMAREQ_ID before programming new route */
    G0B1_DMA1->CH[dma1_ch_idx].CCR &= ~1u;
    G0B1_DMAMUX1->CCR[dma1_ch_idx] = 0u;
    G0B1_DMAMUX1->CCR[dma1_ch_idx] = (uint32_t)(req_id & 0x7Fu);
}

static void g0b1_arm_rx_dma(fastchg_g0b1_port_t *port) {
    /* DMA1 Channel 4 (index 3) <- UCPD1_RX (DMAMUX req 58) */
    g0b1_dma_ch_t *ch = &G0B1_DMA1->CH[3];
    ch->CCR &= ~1u;
    ch->CPAR = (uint32_t)(uintptr_t)&G0B1_UCPD1->RXDR;
    ch->CMAR = (uint32_t)(uintptr_t)port->rx_dma_buf;
    ch->CNDTR = FASTCHG_PD_MAX_RAW_LEN;
    /* MINC=1, PSIZE=8b, MSIZE=8b, PL=High, EN=1 */
    ch->CCR = (1u << 7) | (2u << 12) | 1u;
}

static fastchg_err_t g0b1_ucpd_init(void *ctx) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    if (!port) {
        return FASTCHG_ERR_INVALID_ARG;
    }

    /* Enable RCC clocks: DMA1, GPIOA/B, SYSCFG, UCPD1 */
    G0B1_RCC->AHBENR  |= (1u << 0);            /* DMA1EN */
    G0B1_RCC->IOPENR  |= (1u << 0) | (1u << 1);/* GPIOA/B */
    G0B1_RCC->APBENR2 |= (1u << 0);            /* SYSCFGEN */
    G0B1_RCC->APBENR1 |= (1u << 25);           /* UCPD1EN */

    /* Configure PA8 (CC1) and PB15 (CC2) as Analog (MODER=11b) */
    G0B1_GPIOA->MODER |= (3u << (8u * 2u));
    G0B1_GPIOB->MODER |= (3u << (15u * 2u));

    /* Disable UCPD1 before CFG1 setup */
    G0B1_UCPD1->CFG1 &= ~G0B1_UCPD_CFG1_UCPDEN;

    /* HSI16 (16 MHz): PSC=0, HBITCLKDIV=26 (~592.6 kHz half-bit), TRANSWIN=7, IFRGAP=15 */
    G0B1_UCPD1->CFG1 = (26u << 0) | (15u << 6) | (7u << 11) | (0u << 17) |
                       (0x01Fu << 20) | /* RXORDSETEN: SOP/SOP'/SOP''/HRST/CRST */
                       G0B1_UCPD_CFG1_RXDMAEN | G0B1_UCPD_CFG1_TXDMAEN;

    /* Route DMAMUX1 channels for UCPD1_RX (Ch4->idx3) and UCPD1_TX (Ch5->idx4) */
    g0b1_dmamux_route_safe(3u, G0B1_DMAMUX_REQ_UCPD1_RX);
    g0b1_dmamux_route_safe(4u, G0B1_DMAMUX_REQ_UCPD1_TX);
    g0b1_arm_rx_dma(port);

    /* Enable UCPD1 and interrupts */
    G0B1_UCPD1->CFG1 |= G0B1_UCPD_CFG1_UCPDEN;
    G0B1_UCPD1->IMR = G0B1_UCPD_SR_TXMSGSENT | G0B1_UCPD_SR_TXMSGABT |
                      G0B1_UCPD_SR_TXUND | G0B1_UCPD_SR_RXHRSTDET |
                      G0B1_UCPD_SR_RXMSGEND | G0B1_UCPD_SR_FRSEVT;

    /* Default to Sink Rd + release dead-battery pull-downs via SYSCFG strobe (RM0444 §36.4.4) */
    G0B1_UCPD1->CR = G0B1_UCPD_CR_ANAMODE | (3u << 10) | G0B1_UCPD_CR_FRSRXEN;
    G0B1_SYSCFG->CFGR1 |= G0B1_SYSCFG_CFGR1_UCPD1_STROBE;
    return FASTCHG_OK;
}

static fastchg_err_t g0b1_ucpd_set_cc_term(void *ctx, fastchg_cc_term_t term) {
    uint32_t cr;
    (void)ctx;
    cr = G0B1_UCPD1->CR & ~(G0B1_UCPD_CR_ANAMODE | (3u << 7) | (3u << 10));
    if (term == FASTCHG_CC_TERM_RD) {
        cr |= G0B1_UCPD_CR_ANAMODE | (3u << 10);
    } else if (term == FASTCHG_CC_TERM_RP_DEF) {
        cr |= (1u << 7) | (3u << 10);
    } else if (term == FASTCHG_CC_TERM_RP_1P5A) {
        cr |= (2u << 7) | (3u << 10);
    } else if (term == FASTCHG_CC_TERM_RP_3P0A) {
        cr |= (3u << 7) | (3u << 10);
    }
    G0B1_UCPD1->CR = cr;
    G0B1_SYSCFG->CFGR1 |= G0B1_SYSCFG_CFGR1_UCPD1_STROBE;
    return FASTCHG_OK;
}

static fastchg_err_t g0b1_ucpd_select_cc(void *ctx, fastchg_cc_pin_t pin) {
    (void)ctx;
    if (pin == FASTCHG_CC2) {
        G0B1_UCPD1->CR |= G0B1_UCPD_CR_PHYCCSEL;
    } else {
        G0B1_UCPD1->CR &= ~G0B1_UCPD_CR_PHYCCSEL;
    }
    return FASTCHG_OK;
}

static fastchg_err_t g0b1_ucpd_get_cc(void *ctx, uint8_t *cc1_vstate, uint8_t *cc2_vstate) {
    uint32_t sr = G0B1_UCPD1->SR;
    (void)ctx;
    if (cc1_vstate) { *cc1_vstate = (uint8_t)((sr >> 16) & 3u); }
    if (cc2_vstate) { *cc2_vstate = (uint8_t)((sr >> 18) & 3u); }
    return FASTCHG_OK;
}

static fastchg_err_t g0b1_ucpd_tx_packet(void *ctx, fastchg_sop_t sop, const uint8_t *buf, uint16_t len) {
    fastchg_g0b1_port_t *port = (fastchg_g0b1_port_t *)ctx;
    g0b1_dma_ch_t *ch = &G0B1_DMA1->CH[4]; /* DMA1_Ch5 -> UCPD1_TX */
    uint32_t ord = G0B1_UCPD_ORDSET_SOP;
    if (!port || !buf || len == 0u || len > FASTCHG_PD_MAX_RAW_LEN) {
        return FASTCHG_ERR_INVALID_ARG;
    }
    if (sop == FASTCHG_SOP_PRIME) {
        ord = G0B1_UCPD_ORDSET_SOP1;
    } else if (sop == FASTCHG_SOP_DPRIME) {
        ord = G0B1_UCPD_ORDSET_SOP2;
    }
    memcpy(port->tx_dma_buf, buf, len);

    /* Configure high-priority DMA TX to prevent ES0548 §2.17.1 TXUND */
    ch->CCR &= ~1u;
    ch->CPAR = (uint32_t)(uintptr_t)&G0B1_UCPD1->TXDR;
    ch->CMAR = (uint32_t)(uintptr_t)port->tx_dma_buf;
    ch->CNDTR = len;
    /* DIR=1 (Mem->Periph), MINC=1, PL=VeryHigh (3<<12), EN=1 */
    ch->CCR = (1u << 4) | (1u << 7) | (3u << 12) | 1u;

    G0B1_UCPD1->TX_ORDSETR = ord;
    G0B1_UCPD1->TX_PAYSZR = len;
    G0B1_UCPD1->CR |= G0B1_UCPD_CR_TXSEND;
    return FASTCHG_OK;
}

static fastchg_err_t g0b1_ucpd_tx_hard_reset(void *ctx) {
    (void)ctx;
    G0B1_UCPD1->CR |= G0B1_UCPD_CR_TXHRST;
    return FASTCHG_OK;
}

static fastchg_err_t g0b1_ucpd_tx_cable_reset(void *ctx) {
    (void)ctx;
    G0B1_UCPD1->TX_ORDSETR = G0B1_UCPD_ORDSET_CABLE_RST;
    G0B1_UCPD1->TX_PAYSZR = 0u;
    G0B1_UCPD1->CR |= G0B1_UCPD_CR_TXSEND;
    return FASTCHG_OK;
}

static fastchg_err_t g0b1_ucpd_tx_frs(void *ctx) {
    (void)ctx;
    G0B1_UCPD1->CR |= G0B1_UCPD_CR_FRSTX;
    return FASTCHG_OK;
}

static fastchg_err_t g0b1_ucpd_enable_rx(void *ctx, bool en, bool sop_prime_en) {
    (void)ctx;
    if (en) {
        if (sop_prime_en) {
            G0B1_UCPD1->CFG1 |= (0x07u << 20);
        }
        G0B1_UCPD1->CR |= G0B1_UCPD_CR_PHYRXEN;
    } else {
        G0B1_UCPD1->CR &= ~G0B1_UCPD_CR_PHYRXEN;
    }
    return FASTCHG_OK;
}

static fastchg_err_t g0b1_ucpd_bist(void *ctx, bool en) {
    (void)ctx;
    if (en) {
        G0B1_UCPD1->CR = (G0B1_UCPD1->CR & ~3u) | 2u; /* TXMODE = 10b (BIST Carrier Mode 2) */
        G0B1_UCPD1->CR |= G0B1_UCPD_CR_TXSEND;
    } else {
        G0B1_UCPD1->CR &= ~3u;
    }
    return FASTCHG_OK;
}

void fastchg_g0b1_ucpd1_isr(fastchg_g0b1_port_t *port) {
    uint32_t sr;
    if (!port) {
        return;
    }
    sr = G0B1_UCPD1->SR;

    /* ES0548 §2.17.1 workaround: recover UCPD TX state cleanly on TXUND */
    if ((sr & G0B1_UCPD_SR_TXUND) != 0u) {
        G0B1_DMA1->CH[4].CCR &= ~1u;
        G0B1_UCPD1->ICR = G0B1_UCPD_SR_TXUND;
        G0B1_UCPD1->CFG1 &= ~G0B1_UCPD_CFG1_UCPDEN;
        G0B1_UCPD1->CFG1 |= G0B1_UCPD_CFG1_UCPDEN;
        if (port->prl) {
            pd_prl_on_phy_tx_done(port->prl, FASTCHG_ERR_HW_FAULT);
        }
    }

    if ((sr & G0B1_UCPD_SR_TXMSGSENT) != 0u) {
        G0B1_UCPD1->ICR = G0B1_UCPD_SR_TXMSGSENT;
        if (port->prl) {
            pd_prl_on_phy_tx_done(port->prl, FASTCHG_OK);
        }
    }

    if ((sr & G0B1_UCPD_SR_TXMSGABT) != 0u) {
        G0B1_UCPD1->ICR = G0B1_UCPD_SR_TXMSGABT;
        if (port->prl) {
            pd_prl_on_phy_tx_done(port->prl, FASTCHG_ERR_BUSY);
        }
    }

    if ((sr & G0B1_UCPD_SR_RXHRSTDET) != 0u) {
        G0B1_UCPD1->ICR = G0B1_UCPD_SR_RXHRSTDET;
        if (port->prl) {
            pd_prl_on_phy_hard_reset(port->prl);
        }
    }

    if ((sr & G0B1_UCPD_SR_FRSEVT) != 0u) {
        G0B1_UCPD1->ICR = G0B1_UCPD_SR_FRSEVT;
        if (port->typec) {
            pd_typec_on_frs_rx(port->typec);
        }
    }

    if ((sr & G0B1_UCPD_SR_RXMSGEND) != 0u) {
        uint16_t rx_len = (uint16_t)(G0B1_UCPD1->RX_PAYSZR & 0x3FFu);
        uint8_t ord = (uint8_t)(G0B1_UCPD1->RX_ORDSETR & 7u);
        bool err = ((sr & G0B1_UCPD_SR_RXERR) != 0u);
        fastchg_sop_t sop = (ord == 1u) ? FASTCHG_SOP_PRIME :
                            (ord == 2u) ? FASTCHG_SOP_DPRIME : FASTCHG_SOP;
        G0B1_UCPD1->ICR = G0B1_UCPD_SR_RXMSGEND;
        if (!err && port->prl && rx_len <= FASTCHG_PD_MAX_RAW_LEN) {
            pd_prl_on_phy_rx(port->prl, sop, port->rx_dma_buf, rx_len);
        }
        g0b1_arm_rx_dma(port);
    }
}

void fastchg_g0b1_bind_ucpd(fastchg_g0b1_port_t *port, pd_prl_t *prl, pd_typec_t *typec,
                            fastchg_ucpd_hal_t *out_hal) {
    if (!port || !out_hal) {
        return;
    }
    port->prl = prl;
    port->typec = typec;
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
