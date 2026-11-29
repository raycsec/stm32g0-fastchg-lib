#ifndef FASTCHG_SIM_ENV_H
#define FASTCHG_SIM_ENV_H

#include <stdint.h>
#include <stdbool.h>
#include "fastchg/fastchg.h"

typedef struct {
    uint32_t now_ms;
    uint8_t cc1_state;
    uint8_t cc2_state;
    fastchg_cc_term_t dut_cc_term;
    fastchg_cc_pin_t dut_polarity;
    bool rx_enabled;
    bool frs_sent;
    bool hard_reset_sent;
    bool cable_reset_sent;
    bool bist_active;

    /* Power hardware mock */
    uint32_t vbus_mv;
    int32_t ibus_ma;
    int16_t temp_deci_c;
    bool fet_on;
    bool vconn_on;
    bool bleed_on;
    bool local_power_locked;
    uint32_t load_pulse_count;

    /* CH442E Mux mock */
    fastchg_mux_channel_t mux_ch;

    /* D+/D- Charger/Adapter mock */
    fastchg_dpdm_hw_mode_t dpdm_mode;
    int32_t dut_dp_mv;
    int32_t dut_dm_mv;
    uint32_t peer_dp_mv;
    uint32_t peer_dm_mv;
    bool usb_sof;
    uint32_t qc_up_pulses;
    uint32_t qc_dn_pulses;
    uint8_t ufcs_ver;
    bool ufcs_trigger_power_change;
    uint8_t uart_rx_buf[128];
    uint16_t uart_rx_len;

    /* Vendor mock adapter keys (synthetic test keys only) */
    uint8_t mock_vendor_key[FASTCHG_VENDOR_KEY_LEN];
    uint32_t xiaomi_set_mv;
    uint32_t xiaomi_set_ma;
    uint32_t xiaomi_hb_count;
    uint32_t vooc_wdt_count;
    uint32_t vivo_hb_count;
    uint32_t scp_set_mv;
    uint32_t scp_set_ma;
    bool vendor_mode_vivo;
    bool vendor_mode_scp;
    bool vendor_mode_fcp;
    bool vendor_mode_afc;

    /* Mock PD 3.3 Peer & E-Marker Cable */
    pd_prl_t *dut_prl;
    uint8_t peer_msg_id[3];
    bool drop_goodcrc;
    bool peer_reject_next;
    bool cable_is_5a_epr;
    bool cable_is_active;
    uint32_t peer_last_rx_type;
    uint16_t peer_last_ext_len;
    uint8_t peer_last_ext_buf[FASTCHG_EXT_BUF_SIZE];
    uint32_t peer_rx_count;
    uint32_t pps_hb_rx_count;
    uint32_t epr_ka_rx_count;

    /* Mock BMS */
    uint8_t bat_count;
    fastchg_battery_info_t bats[FASTCHG_MAX_BATTERIES];
    uint8_t vdedb_rx_len;
    uint8_t sec_req_count;
    uint8_t fw_req_count;

    /* Per-instance HAL structs for concurrent multi-port simulation */
    fastchg_ucpd_hal_t hal_ucpd;
    fastchg_dpdm_hal_t hal_dpdm;
    fastchg_power_ops_t hal_pwr;
    fastchg_mux_ops_t hal_mux;
    fastchg_bms_ops_t hal_bms;
    fastchg_cfg_ops_t hal_cfg;
    fastchg_time_ops_t hal_time;
} sim_env_t;

void sim_env_init(sim_env_t *env, fastchg_ctx_t *fc, pd_typec_port_mode_t mode);
void sim_env_advance_ms(sim_env_t *env, fastchg_ctx_t *fc, uint32_t dt_ms);

/* Inject PD messages from simulated Peer / Cable into DUT PRL */
void sim_peer_send_ctrl(sim_env_t *env, fastchg_sop_t sop, uint8_t type);
void sim_peer_send_data(sim_env_t *env, fastchg_sop_t sop, uint8_t type, const uint32_t *objs, uint8_t ndo);
void sim_peer_send_ext(sim_env_t *env, fastchg_sop_t sop, uint8_t type, const uint8_t *payload, uint16_t len);
void sim_peer_send_src_caps_pd33_epr(sim_env_t *env, bool include_epr_flag);

#endif
