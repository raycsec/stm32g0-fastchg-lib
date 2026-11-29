#ifndef FASTCHG_PORT_G0B1_H
#define FASTCHG_PORT_G0B1_H

#include <stdint.h>
#include <stdbool.h>
#include "fastchg/config.h"
#include "fastchg/hal_ops.h"
#if FASTCHG_ENABLE_PD
#include "fastchg/pd_prl.h"
#include "fastchg/pd_typec.h"
#endif

/* Optional board-level overrides for custom 1-Wire / VOOC / external USB Hub SOF detection */
typedef fastchg_err_t (*fastchg_g0b1_onewire_cb_t)(void *user_ctx, const uint8_t *tx, uint16_t tx_len,
                                                   uint8_t *rx, uint16_t max_rx, uint16_t *out_rx, uint16_t ui_us);
typedef fastchg_err_t (*fastchg_g0b1_vooc_cb_t)(void *user_ctx, uint16_t tx_word, uint8_t bits, uint16_t *rx_word);
typedef bool (*fastchg_g0b1_usb_sof_cb_t)(void *user_ctx);

typedef struct {
#if FASTCHG_ENABLE_PD
    pd_prl_t *prl;
    pd_typec_t *typec;
    uint8_t ucpd_inst;        /* 1 = UCPD1 (PA8/PB15, default), 2 = UCPD2 (PD0/PD2) */
    uint8_t ucpd_rx_dma_idx;  /* 0-based DMA1 channel index (default: UCPD1=3/Ch4, UCPD2=5/Ch6) */
    uint8_t ucpd_tx_dma_idx;  /* 0-based DMA1 channel index (default: UCPD1=4/Ch5, UCPD2=6/Ch7) */
    volatile bool tx_busy;
    volatile bool tx_draining;
    volatile bool pending_tx_valid;
    volatile bool pending_bist_enter;
    fastchg_sop_t pending_tx_sop;
    uint16_t pending_tx_len;
    uint8_t rx_dma_buf[FASTCHG_PD_MAX_RAW_LEN];
    uint8_t tx_dma_buf[FASTCHG_PD_MAX_RAW_LEN];
    uint8_t pending_tx_buf[FASTCHG_PD_MAX_RAW_LEN];
#endif
    volatile uint16_t adc_dma_buf[4]; /* [0]=VBUS, [1]=IBUS, [2]=DP, [3]=DM */
    uint8_t uart_tx_dma_buf[64];
    uint8_t uart_rx_dma_buf[80];
    uint32_t sysclk_hz;       /* System/APB clock in Hz (0 -> defaults to 64000000 Hz) */
    uint32_t vdda_mv;
    uint16_t uart_rx_timeout_ms; /* Sync UART RX timeout if uart_async_mode==false (0 -> 5 ms) */
    uint16_t last_usb_fn;
    volatile uint16_t uart_rx_len;
    volatile bool uart_tx_busy;
    volatile bool uart_rx_ready;
    bool uart_async_mode;     /* true = zero-wait ISR/DMA UART for event-loop UFCS Source; false = bounded IDLE wait for sync Sink */
    volatile bool qc_pulse_active;
    volatile bool qc_pulse_is_dp;
    fastchg_mux_channel_t mux_ch;
    fastchg_g0b1_onewire_cb_t onewire_cb;
    fastchg_g0b1_vooc_cb_t vooc_cb;
    fastchg_g0b1_usb_sof_cb_t usb_sof_cb;
    void *board_ctx;
} fastchg_g0b1_port_t;

/* Configure system/APB clock (default 64 MHz if omitted or 0) */
void fastchg_g0b1_set_sysclk(fastchg_g0b1_port_t *port, uint32_t sysclk_hz);

#if FASTCHG_ENABLE_PD
/* Bind UCPD1 (default Ch4/Ch5) or UCPD1/UCPD2 with custom DMA1 channel indices (0..6) */
void fastchg_g0b1_bind_ucpd(fastchg_g0b1_port_t *port, pd_prl_t *prl, pd_typec_t *typec,
                            fastchg_ucpd_hal_t *out_hal);
void fastchg_g0b1_bind_ucpd_ex(fastchg_g0b1_port_t *port, uint8_t ucpd_inst,
                               uint8_t rx_dma_idx, uint8_t tx_dma_idx,
                               pd_prl_t *prl, pd_typec_t *typec,
                               fastchg_ucpd_hal_t *out_hal);
/* Hardware ISR entry point: invoke from UCPD1_2_IRQHandler() for each bound UCPD port */
void fastchg_g0b1_ucpd_isr(fastchg_g0b1_port_t *port);
void fastchg_g0b1_ucpd1_isr(fastchg_g0b1_port_t *port);
#endif

void fastchg_g0b1_bind_dpdm(fastchg_g0b1_port_t *port, uint32_t vdda_mv,
                            fastchg_dpdm_hal_t *out_dpdm, fastchg_mux_ops_t *out_mux);
void fastchg_g0b1_bind_time(fastchg_g0b1_port_t *port, fastchg_time_ops_t *out_time);

/* Non-blocking hardware ISR hooks for TIM3 (QC3 OPM pulse) and USART3 (UFCS async DMA+IDLE) */
void fastchg_g0b1_tim3_isr(fastchg_g0b1_port_t *port);
void fastchg_g0b1_usart3_isr(fastchg_g0b1_port_t *port);

/* Hardware ADC1 + AWD1/2 + TIM1_BKIN initialization */
void fastchg_g0b1_adc_awd_init(fastchg_g0b1_port_t *port, uint16_t vbus_ovp_raw, uint16_t ibus_ocp_raw);

#endif
