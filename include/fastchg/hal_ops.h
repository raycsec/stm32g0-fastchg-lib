#ifndef FASTCHG_HAL_OPS_H
#define FASTCHG_HAL_OPS_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "fastchg/types.h"

typedef enum {
    FASTCHG_SOP = 0,
    FASTCHG_SOP_PRIME = 1,
    FASTCHG_SOP_DPRIME = 2,
    FASTCHG_HARD_RESET = 3,
    FASTCHG_CABLE_RESET = 4
} fastchg_sop_t;

typedef enum {
    FASTCHG_CC_TERM_OPEN = 0,
    FASTCHG_CC_TERM_RD = 1,
    FASTCHG_CC_TERM_RP_DEF = 2,
    FASTCHG_CC_TERM_RP_1P5A = 3,
    FASTCHG_CC_TERM_RP_3P0A = 4
} fastchg_cc_term_t;

typedef enum {
    FASTCHG_MUX_CH0_MCU = 0,
    FASTCHG_MUX_CH1_USB_HUB = 1,
    FASTCHG_MUX_HIZ = 2
} fastchg_mux_channel_t;

typedef struct {
    uint32_t (*now_ms)(void *ctx);
    uint32_t (*now_us)(void *ctx);
    void *ctx;
} fastchg_time_ops_t;

typedef struct {
    fastchg_err_t (*init)(void *ctx);
    fastchg_err_t (*set_cc_termination)(void *ctx, fastchg_cc_term_t term);
    fastchg_err_t (*select_cc_polarity)(void *ctx, fastchg_cc_pin_t pin);
    fastchg_err_t (*get_cc_state)(void *ctx, uint8_t *cc1_vstate, uint8_t *cc2_vstate);
    fastchg_err_t (*tx_packet)(void *ctx, fastchg_sop_t sop, const uint8_t *buf, uint16_t len);
    fastchg_err_t (*tx_hard_reset)(void *ctx);
    fastchg_err_t (*tx_cable_reset)(void *ctx);
    fastchg_err_t (*tx_frs_signal)(void *ctx);
    fastchg_err_t (*enable_rx)(void *ctx, bool en, bool sop_prime_en);
    fastchg_err_t (*set_bist_carrier)(void *ctx, bool en);
    void *ctx;
} fastchg_ucpd_hal_t;

typedef enum {
    FASTCHG_DPDM_MODE_HIZ = 0,
    FASTCHG_DPDM_MODE_DAC_ADC = 1,
    FASTCHG_DPDM_MODE_UFCS_UART = 2,
    FASTCHG_DPDM_MODE_PULSE_1WIRE = 3,
    FASTCHG_DPDM_MODE_VOOC_SYNC = 4
} fastchg_dpdm_hw_mode_t;

typedef struct {
    fastchg_err_t (*set_mode)(void *ctx, fastchg_dpdm_hw_mode_t mode);
    fastchg_err_t (*set_dp_mv)(void *ctx, int32_t mv); /* <0 = Hi-Z */
    fastchg_err_t (*set_dm_mv)(void *ctx, int32_t mv); /* <0 = Hi-Z */
    fastchg_err_t (*read_dpdm_mv)(void *ctx, uint32_t *dp_mv, uint32_t *dm_mv);
    fastchg_err_t (*set_comp_thresh_mv)(void *ctx, uint32_t mv);
    fastchg_err_t (*qc_pulse)(void *ctx, bool is_dp, uint16_t pulse_us);
    fastchg_err_t (*uart_tx)(void *ctx, const uint8_t *buf, uint16_t len);
    fastchg_err_t (*uart_rx)(void *ctx, uint8_t *buf, uint16_t max_len, uint16_t *out_len);
    fastchg_err_t (*onewire_xfer)(void *ctx, const uint8_t *tx, uint16_t tx_len,
                                  uint8_t *rx, uint16_t max_rx, uint16_t *out_rx, uint16_t ui_us);
    fastchg_err_t (*vooc_xfer_word)(void *ctx, uint16_t tx_word, uint8_t bits, uint16_t *rx_word);
    bool (*usb_sof_detected)(void *ctx);
    void *ctx;
} fastchg_dpdm_hal_t;

typedef struct {
    fastchg_err_t (*set_vbus_target)(void *ctx, uint32_t mv, uint32_t ma, uint16_t slew_mv_per_ms);
    fastchg_err_t (*set_vbus_fet)(void *ctx, bool en);
    fastchg_err_t (*set_vconn)(void *ctx, fastchg_cc_pin_t pin, bool en);
    fastchg_err_t (*set_vbus_bleed)(void *ctx, bool en);
    fastchg_err_t (*pulse_load)(void *ctx, uint32_t current_ma, uint16_t duration_ms);
    fastchg_err_t (*read_telemetry)(void *ctx, uint32_t *vbus_mv, int32_t *ibus_ma, int16_t *temp_deci_c);
    fastchg_err_t (*lock_local_power)(void *ctx, bool lock);
    void *ctx;
} fastchg_power_ops_t;

typedef struct {
    uint8_t (*get_battery_count)(void *ctx);
    fastchg_err_t (*get_battery_info)(void *ctx, uint8_t slot, fastchg_battery_info_t *out);
    fastchg_err_t (*get_vdedb_payload)(void *ctx, uint32_t vdm_hdr, uint8_t *out_buf,
                                       uint16_t max_len, uint16_t *out_len);
    fastchg_err_t (*on_vdedb_rx)(void *ctx, uint32_t vdm_hdr, const uint8_t *data, uint16_t len);
    void *ctx;
} fastchg_bms_ops_t;

typedef struct {
    uint16_t vid;
    uint16_t pid;
    uint32_t xid;
    uint8_t fw_rev;
    uint8_t hw_rev;
    uint8_t pdp_w;
    uint8_t max_pdp_w;
    uint16_t country_code; /* Alpha-2 ASCII e.g. 'U'<<8|'S' or 'C'<<8|'N' */
    const char *manufacturer_str;
    const uint8_t *country_info;
    uint8_t country_info_len;
    fastchg_err_t (*on_security_msg)(void *ctx, const uint8_t *req, uint16_t req_len,
                                     uint8_t *resp, uint16_t max_resp, uint16_t *resp_len);
    fastchg_err_t (*on_fw_update_msg)(void *ctx, const uint8_t *req, uint16_t req_len,
                                      uint8_t *resp, uint16_t max_resp, uint16_t *resp_len);
    void *ctx;
} fastchg_cfg_ops_t;

typedef struct {
    fastchg_err_t (*set_channel)(void *ctx, fastchg_mux_channel_t ch);
    fastchg_mux_channel_t (*get_channel)(void *ctx);
    void *ctx;
} fastchg_mux_ops_t;

#endif
