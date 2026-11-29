#ifndef FASTCHG_PD_EXT_MSGS_H
#define FASTCHG_PD_EXT_MSGS_H

#include <stdint.h>
#include <stdbool.h>
#include "fastchg/types.h"
#include "fastchg/hal_ops.h"
#include "fastchg/pd_prl.h"

#if FASTCHG_ENABLE_PD

typedef struct {
    const fastchg_cfg_ops_t *cfg;
    const fastchg_bms_ops_t *bms;
    const fastchg_power_ops_t *pwr;

    fastchg_peer_info_t peer_info;
#if FASTCHG_ENABLE_PD_EXT_MSGS
    fastchg_battery_info_t peer_bat[2];
    uint32_t last_rx_ado;
    uint32_t last_vdedb_hdr;
    uint16_t last_vdedb_len;
    /* Points into shared pd_prl.ext_buf (zero duplicate 260B RAM allocation) */
    const uint8_t *last_vdedb_ptr;
#endif


    void (*uvdm_rx_cb)(void *user_ctx, uint16_t svid, const uint32_t *vdos, uint8_t count);
    void *uvdm_user_ctx;

    uint8_t local_event_flags;
    uint8_t local_temp_status;
    uint8_t local_pps_flags;
    uint8_t active_source_pdp_w;
    bool local_shared_capacity;
} pd_ext_engine_t;

void pd_ext_init(pd_ext_engine_t *eng, const fastchg_cfg_ops_t *cfg,
                 const fastchg_bms_ops_t *bms, const fastchg_power_ops_t *pwr);

bool pd_ext_handle_rx(pd_ext_engine_t *eng, pd_prl_t *prl, const pd_prl_msg_t *msg,
                      fastchg_pdo_info_t *peer_epr_pdos_out, uint8_t *peer_epr_cnt_io);

fastchg_err_t pd_ext_send_alert(pd_ext_engine_t *eng, pd_prl_t *prl,
                                uint32_t ado_type_bits, uint8_t fixed_bat_mask, uint8_t hotswap_mask);

#if FASTCHG_ENABLE_PD_EXT_MSGS
fastchg_err_t pd_ext_req_scedb(pd_prl_t *prl);
fastchg_err_t pd_ext_req_skedb(pd_prl_t *prl);
fastchg_err_t pd_ext_req_status(pd_prl_t *prl);
fastchg_err_t pd_ext_req_bat_cap(pd_prl_t *prl, uint8_t bat_ref);
fastchg_err_t pd_ext_req_bat_status(pd_prl_t *prl, uint8_t bat_ref);
fastchg_err_t pd_ext_req_manuf_info(pd_prl_t *prl, fastchg_sop_t sop, uint8_t target, uint8_t ref);
fastchg_err_t pd_ext_req_pps_status(pd_prl_t *prl);
fastchg_err_t pd_ext_req_country_codes(pd_prl_t *prl);
fastchg_err_t pd_ext_req_country_info(pd_prl_t *prl, uint16_t country_code);
fastchg_err_t pd_ext_req_source_info(pd_prl_t *prl);
fastchg_err_t pd_ext_req_revision(pd_prl_t *prl, fastchg_sop_t sop);
fastchg_err_t pd_ext_send_vdedb(pd_prl_t *prl, uint32_t vdm_hdr, const uint8_t *payload, uint16_t len);
fastchg_err_t pd_ext_send_security_req(pd_prl_t *prl, const uint8_t *data, uint16_t len);
fastchg_err_t pd_ext_send_fw_update_req(pd_prl_t *prl, const uint8_t *data, uint16_t len);
#endif

#endif
#endif
