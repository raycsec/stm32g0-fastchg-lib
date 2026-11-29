#ifndef FASTCHG_PORT_G0B1_H
#define FASTCHG_PORT_G0B1_H

#include <stdint.h>
#include "fastchg/config.h"
#include "fastchg/hal_ops.h"
#if FASTCHG_ENABLE_PD
#include "fastchg/pd_prl.h"
#include "fastchg/pd_typec.h"
#endif

typedef struct {
#if FASTCHG_ENABLE_PD
    pd_prl_t *prl;
    pd_typec_t *typec;
    volatile bool tx_busy;
    volatile bool tx_draining;
    uint8_t rx_dma_buf[FASTCHG_PD_MAX_RAW_LEN];
    uint8_t tx_dma_buf[FASTCHG_PD_MAX_RAW_LEN];
#endif
    volatile uint16_t adc_dma_buf[4]; /* [0]=VBUS, [1]=IBUS, [2]=DP, [3]=DM */
    uint8_t uart_tx_dma_buf[64];
    uint8_t uart_rx_dma_buf[80];
    uint32_t vdda_mv;
    fastchg_mux_channel_t mux_ch;
} fastchg_g0b1_port_t;

#if FASTCHG_ENABLE_PD
void fastchg_g0b1_bind_ucpd(fastchg_g0b1_port_t *port, pd_prl_t *prl, pd_typec_t *typec,
                            fastchg_ucpd_hal_t *out_hal);
/* Hardware ISR entry point: invoke from UCPD1_2_IRQHandler() */
void fastchg_g0b1_ucpd1_isr(fastchg_g0b1_port_t *port);
#endif

void fastchg_g0b1_bind_dpdm(fastchg_g0b1_port_t *port, uint32_t vdda_mv,
                            fastchg_dpdm_hal_t *out_dpdm, fastchg_mux_ops_t *out_mux);
void fastchg_g0b1_bind_time(fastchg_g0b1_port_t *port, fastchg_time_ops_t *out_time);

/* Hardware ADC1 + AWD1/2 + TIM1_BKIN initialization */
void fastchg_g0b1_adc_awd_init(fastchg_g0b1_port_t *port, uint16_t vbus_ovp_raw, uint16_t ibus_ocp_raw);

#endif
