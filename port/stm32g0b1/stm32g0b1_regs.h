#ifndef FASTCHG_STM32G0B1_REGS_H
#define FASTCHG_STM32G0B1_REGS_H

#include <stdint.h>

/* RM0444 Rev 6 Verified Peripheral Register Layouts for STM32G0B1CET6 */

typedef struct {
    volatile uint32_t CFG1;
    volatile uint32_t CFG2;
    volatile uint32_t RESERVED0;
    volatile uint32_t CR;
    volatile uint32_t IMR;
    volatile uint32_t SR;
    volatile uint32_t ICR;
    volatile uint32_t TX_ORDSETR;
    volatile uint32_t TX_PAYSZR;
    volatile uint32_t TXDR;
    volatile uint32_t RX_ORDSETR;
    volatile uint32_t RX_PAYSZR;
    volatile uint32_t RXDR;
    volatile uint32_t RX_ORDEXTR1;
    volatile uint32_t RX_ORDEXTR2;
} g0b1_ucpd_t;

typedef struct {
    volatile uint32_t DR;
    volatile uint32_t IDR;
    volatile uint32_t CR;
    volatile uint32_t RESERVED0;
    volatile uint32_t INIT;
    volatile uint32_t POL;
} g0b1_crc_t;

typedef struct {
    volatile uint32_t CCR;
    volatile uint32_t CNDTR;
    volatile uint32_t CPAR;
    volatile uint32_t CMAR;
    volatile uint32_t RESERVED0;
} g0b1_dma_ch_t;

typedef struct {
    volatile uint32_t ISR;
    volatile uint32_t IFCR;
    g0b1_dma_ch_t CH[7];
} g0b1_dma_t;

typedef struct {
    volatile uint32_t CCR[12]; /* 0-indexed: CH0..6 -> DMA1_Ch1..7, CH7..11 -> DMA2_Ch1..5 */
} g0b1_dmamux_t;

typedef struct {
    volatile uint32_t CR;
    volatile uint32_t SWTRGR;
    volatile uint32_t DHR12R1;
    volatile uint32_t DHR12L1;
    volatile uint32_t DHR8R1;
    volatile uint32_t DHR12R2;
    volatile uint32_t DHR12L2;
    volatile uint32_t DHR8R2;
    volatile uint32_t DHR12RD;
    volatile uint32_t DHR12LD;
    volatile uint32_t DHR8RD;
    volatile uint32_t DOR1;
    volatile uint32_t DOR2;
    volatile uint32_t SR;
    volatile uint32_t CCR;
    volatile uint32_t MCR;
} g0b1_dac_t;

typedef struct {
    volatile uint32_t CSR1;
    volatile uint32_t CSR2;
    volatile uint32_t CSR3;
} g0b1_comp_t;

typedef struct {
    volatile uint32_t ISR;
    volatile uint32_t IER;
    volatile uint32_t CR;
    volatile uint32_t CFGR1;
    volatile uint32_t CFGR2;
    volatile uint32_t SMPR;
    volatile uint32_t RESERVED0[2];
    volatile uint32_t AWD1TR;
    volatile uint32_t AWD2TR;
    volatile uint32_t CHSELR;
    volatile uint32_t AWD3TR;
    volatile uint32_t RESERVED1[4];
    volatile uint32_t DR;
    volatile uint32_t RESERVED2[23];
    volatile uint32_t AWD2CR;
} g0b1_adc_t;

typedef struct {
    volatile uint32_t CR1;
    volatile uint32_t CR2;
    volatile uint32_t CR3;
    volatile uint32_t BRR;
    volatile uint32_t GTPR;
    volatile uint32_t RTOR;
    volatile uint32_t RQR;
    volatile uint32_t ISR;
    volatile uint32_t ICR;
    volatile uint32_t RDR;
    volatile uint32_t TDR;
    volatile uint32_t PRESC;
} g0b1_usart_t;

typedef struct {
    volatile uint32_t CR1;
    volatile uint32_t CR2;
    volatile uint32_t SMCR;
    volatile uint32_t DIER;
    volatile uint32_t SR;
    volatile uint32_t EGR;
    volatile uint32_t CCMR1;
    volatile uint32_t CCMR2;
    volatile uint32_t CCER;
    volatile uint32_t CNT;
    volatile uint32_t PSC;
    volatile uint32_t ARR;
    volatile uint32_t RCR;
    volatile uint32_t CCR1;
    volatile uint32_t CCR2;
    volatile uint32_t CCR3;
    volatile uint32_t CCR4;
    volatile uint32_t BDTR;
    volatile uint32_t RESERVED0[6];
    volatile uint32_t AF1;
} g0b1_tim_t;

typedef struct {
    volatile uint32_t MODER;
    volatile uint32_t OTYPER;
    volatile uint32_t OSPEEDR;
    volatile uint32_t PUPDR;
    volatile uint32_t IDR;
    volatile uint32_t ODR;
    volatile uint32_t BSRR;
    volatile uint32_t LCKR;
    volatile uint32_t AFR[2];
    volatile uint32_t BRR;
} g0b1_gpio_t;

/* USB_DRD_FS (RM0444 §35.6, base 0x40005C00) */
typedef struct {
    volatile uint32_t CHEPR[8];
    volatile uint32_t RESERVED0[8];
    volatile uint32_t CNTR;
    volatile uint32_t ISTR;
    volatile uint32_t FNR;
    volatile uint32_t DADDR;
    volatile uint32_t RESERVED1;
    volatile uint32_t LPMCSR;
    volatile uint32_t BCDR;
} g0b1_usb_t;

typedef struct {
    volatile uint32_t CFGR1;
    volatile uint32_t RESERVED0[5];
    volatile uint32_t CFGR2;
} g0b1_syscfg_t;

typedef struct {
    volatile uint32_t CR;
    volatile uint32_t ICSCR;
    volatile uint32_t CFGR;
    volatile uint32_t PLLCFGR;
    volatile uint32_t RESERVED0;
    volatile uint32_t CRRCR;
    volatile uint32_t CIER;
    volatile uint32_t CIFR;
    volatile uint32_t CICR;
    volatile uint32_t IOPRSTR;
    volatile uint32_t AHBRSTR;
    volatile uint32_t APBRSTR1;
    volatile uint32_t APBRSTR2;
    volatile uint32_t IOPENR;
    volatile uint32_t AHBENR;
    volatile uint32_t APBENR1;
    volatile uint32_t APBENR2;
    volatile uint32_t IOPSMENR;
    volatile uint32_t AHBSMENR;
    volatile uint32_t APBSMENR1;
    volatile uint32_t APBSMENR2;
    volatile uint32_t CCIPR;
} g0b1_rcc_t;

/* RM0444 Verified DMAMUX1 Request IDs (Table 60) */
#define G0B1_DMAMUX_REQ_ADC1        5u
#define G0B1_DMAMUX_REQ_USART3_RX   54u
#define G0B1_DMAMUX_REQ_USART3_TX   55u
#define G0B1_DMAMUX_REQ_UCPD1_RX    58u
#define G0B1_DMAMUX_REQ_UCPD1_TX    59u
#define G0B1_DMAMUX_REQ_UCPD2_RX    60u
#define G0B1_DMAMUX_REQ_UCPD2_TX    61u

/* UCPD1/UCPD2 Key Bitfields (RM0444 §36.7) */
#define G0B1_UCPD_CFG1_UCPDEN       (1u << 31)
#define G0B1_UCPD_CFG1_RXDMAEN      (1u << 30)
#define G0B1_UCPD_CFG1_TXDMAEN      (1u << 29)
#define G0B1_UCPD_CR_TXSEND         (1u << 2)
#define G0B1_UCPD_CR_TXHRST         (1u << 3)
#define G0B1_UCPD_CR_PHYRXEN        (1u << 5)
#define G0B1_UCPD_CR_PHYCCSEL       (1u << 6)
#define G0B1_UCPD_CR_ANAMODE        (1u << 9)
#define G0B1_UCPD_CR_FRSRXEN        (1u << 16)
#define G0B1_UCPD_CR_FRSTX          (1u << 17)
#define G0B1_UCPD_SR_TXMSGDISC      (1u << 1)
#define G0B1_UCPD_SR_TXMSGSENT      (1u << 2)
#define G0B1_UCPD_SR_TXMSGABT       (1u << 3)
#define G0B1_UCPD_SR_TXUND          (1u << 6)
#define G0B1_UCPD_SR_RXHRSTDET      (1u << 10)
#define G0B1_UCPD_SR_RXOVR          (1u << 11)
#define G0B1_UCPD_SR_RXMSGEND       (1u << 12)
#define G0B1_UCPD_SR_RXERR          (1u << 13)
#define G0B1_UCPD_SR_FRSEVT         (1u << 20)

/* UCPD Ordered Sets (RM0444 §36.7.8: 4b5b Sync1=0x18, Sync2=0x11, Sync3=0x06, RST1=0x07) */
#define G0B1_UCPD_ORDSET_SOP        0x0008E318u
#define G0B1_UCPD_ORDSET_SOP1       0x00031B18u
#define G0B1_UCPD_ORDSET_SOP2       0x000360D8u
#define G0B1_UCPD_ORDSET_CABLE_RST  0x00031F07u

/* SYSCFG_CFGR1 dead-battery strobes (RM0444 §10.1.1) */
#define G0B1_SYSCFG_CFGR1_UCPD1_STROBE (1u << 9)
#define G0B1_SYSCFG_CFGR1_UCPD2_STROBE (1u << 10)

/* CRC_CR bitfields */
#define G0B1_CRC_CR_RESET           (1u << 0)
#define G0B1_CRC_CR_POLYSIZE_32     (0u << 3)
#define G0B1_CRC_CR_POLYSIZE_16     (1u << 3)
#define G0B1_CRC_CR_POLYSIZE_8      (2u << 3)
#define G0B1_CRC_CR_REV_IN_BYTE     (1u << 5)
#define G0B1_CRC_CR_REV_OUT         (1u << 7)

#ifdef FASTCHG_STM32G0B1_SIM_MMIO
typedef struct {
    g0b1_ucpd_t ucpd1;
    g0b1_ucpd_t ucpd2;
    g0b1_crc_t crc;
    g0b1_dma_t dma1;
    g0b1_dmamux_t dmamux1;
    g0b1_dac_t dac1;
    g0b1_comp_t comp;
    g0b1_adc_t adc1;
    g0b1_usart_t usart3;
    g0b1_usb_t usb;
    g0b1_tim_t tim1;
    g0b1_tim_t tim2;
    g0b1_tim_t tim3;
    g0b1_gpio_t gpioa;
    g0b1_gpio_t gpiob;
    g0b1_gpio_t gpiod;
    g0b1_syscfg_t syscfg;
    g0b1_rcc_t rcc;
} g0b1_sim_mmio_t;

extern g0b1_sim_mmio_t g_fastchg_g0b1_mmio;

#define G0B1_UCPD1   (&g_fastchg_g0b1_mmio.ucpd1)
#define G0B1_UCPD2   (&g_fastchg_g0b1_mmio.ucpd2)
#define G0B1_CRC     (&g_fastchg_g0b1_mmio.crc)
#define G0B1_DMA1    (&g_fastchg_g0b1_mmio.dma1)
#define G0B1_DMAMUX1 (&g_fastchg_g0b1_mmio.dmamux1)
#define G0B1_DAC1    (&g_fastchg_g0b1_mmio.dac1)
#define G0B1_COMP    (&g_fastchg_g0b1_mmio.comp)
#define G0B1_ADC1    (&g_fastchg_g0b1_mmio.adc1)
#define G0B1_USART3  (&g_fastchg_g0b1_mmio.usart3)
#define G0B1_USB     (&g_fastchg_g0b1_mmio.usb)
#define G0B1_TIM1    (&g_fastchg_g0b1_mmio.tim1)
#define G0B1_TIM2    (&g_fastchg_g0b1_mmio.tim2)
#define G0B1_TIM3    (&g_fastchg_g0b1_mmio.tim3)
#define G0B1_GPIOA   (&g_fastchg_g0b1_mmio.gpioa)
#define G0B1_GPIOB   (&g_fastchg_g0b1_mmio.gpiob)
#define G0B1_GPIOD   (&g_fastchg_g0b1_mmio.gpiod)
#define G0B1_SYSCFG  (&g_fastchg_g0b1_mmio.syscfg)
#define G0B1_RCC     (&g_fastchg_g0b1_mmio.rcc)
#else
#define G0B1_TIM2    ((g0b1_tim_t *)0x40000000UL)
#define G0B1_TIM3    ((g0b1_tim_t *)0x40000400UL)
#define G0B1_USART3  ((g0b1_usart_t *)0x40004800UL)
#define G0B1_USB     ((g0b1_usb_t *)0x40005C00UL)
#define G0B1_DAC1    ((g0b1_dac_t *)0x40007400UL)
#define G0B1_UCPD1   ((g0b1_ucpd_t *)0x4000A000UL)
#define G0B1_UCPD2   ((g0b1_ucpd_t *)0x4000A400UL)
#define G0B1_SYSCFG  ((g0b1_syscfg_t *)0x40010000UL)
#define G0B1_COMP    ((g0b1_comp_t *)0x40010200UL)
#define G0B1_ADC1    ((g0b1_adc_t *)0x40012400UL)
#define G0B1_TIM1    ((g0b1_tim_t *)0x40012C00UL)
#define G0B1_DMA1    ((g0b1_dma_t *)0x40020000UL)
#define G0B1_DMAMUX1 ((g0b1_dmamux_t *)0x40020800UL)
#define G0B1_RCC     ((g0b1_rcc_t *)0x40021000UL)
#define G0B1_CRC     ((g0b1_crc_t *)0x40023000UL)
#define G0B1_GPIOA   ((g0b1_gpio_t *)0x50000000UL)
#define G0B1_GPIOB   ((g0b1_gpio_t *)0x50000400UL)
#define G0B1_GPIOD   ((g0b1_gpio_t *)0x50000C00UL)
#endif

#endif
