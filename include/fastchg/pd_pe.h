#ifndef FASTCHG_PD_PE_H
#define FASTCHG_PD_PE_H

#include <stdint.h>
#include <stdbool.h>
#include "fastchg/types.h"
#include "fastchg/hal_ops.h"
#include "fastchg/interlock.h"
#include "fastchg/pd_prl.h"
#include "fastchg/pd_typec.h"
#include "fastchg/pd_ext_msgs.h"

#if FASTCHG_ENABLE_PD

typedef enum {
    PE_STATE_DISABLED = 0,
    PE_SNK_STARTUP,
    PE_SNK_WAIT_CAP,
    PE_SNK_EVAL_CAP,
    PE_SNK_SELECT_CAP,
    PE_SNK_TRANSITION,
    PE_SNK_READY,
    PE_SNK_EPR_ENTER,
    PE_SNK_EPR_WAIT_CAP,
    PE_SRC_STARTUP,
    PE_SRC_PREBUILD_5V,
    PE_SRC_SEND_CAP,
    PE_SRC_WAIT_REQ,
    PE_SRC_NEGOTIATE,
    PE_SRC_RAMP_VBUS,
    PE_SRC_READY,
    PE_SRC_DISABLED,
    PE_SRC_BLEED_SAFE0V,
    PE_SWAP_IN_PROGRESS,
    PE_PRS_SNK_WAIT_SRC_OFF,
    PE_PRS_SRC_OFF,
    PE_VCONN_WAIT_PS_RDY,
    PE_HARD_RESET
} pd_pe_state_t;

typedef struct {
    bool active;
    uint16_t target_mv;
    uint16_t target_ma;
    uint16_t step_mv;
    uint16_t interval_ms;
    uint32_t last_step_ms;
} pd_pe_dyn_ramp_t;

typedef struct {
    pd_prl_t prl;
    pd_typec_t typec;
    pd_ext_engine_t ext;
    const fastchg_power_ops_t *pwr;
    const fastchg_time_ops_t *time_ops;
    fastchg_interlock_t *interlock;
    const fastchg_limits_t *limits;

    pd_pe_state_t state;
    uint32_t state_ts_ms;
    uint32_t pps_hb_ts_ms;
    uint32_t epr_hb_ts_ms;

    volatile uint8_t flags;
    volatile uint8_t deferred_tx_flags;
    uint8_t epr_enter_ack;
    uint8_t epr_ka_missed;
    uint8_t active_pdo_pos;
    uint8_t pending_swap_cmd;
    uint8_t interrogate_step;
    uint8_t snk_wait_cap_retries;
    bool prs_send_ps_rdy;
    uint16_t contract_mv;
    uint16_t contract_ma;
    uint16_t req_mv;
    uint16_t req_ma;
    uint32_t last_rdo;
    uint32_t last_rdo_pdo;
    /* Rollback snapshot for REJECT/WAIT/timeout recovery */
    uint8_t prev_req_flags;
    uint8_t prev_pdo_pos;
    uint16_t prev_req_mv;
    uint16_t prev_req_ma;
    uint32_t prev_rdo;
    uint32_t prev_rdo_pdo;
    uint32_t last_enter_usb_eudo;

    uint8_t peer_pdo_count;
    fastchg_pdo_info_t peer_pdos[FASTCHG_MAX_PDOS];

#if FASTCHG_ENABLE_PD_SOURCE
    uint8_t src_pdo_count;
    uint32_t src_pdos[FASTCHG_MAX_PDOS];
    uint16_t src_target_mv;
    uint16_t src_target_ma;
    uint32_t bleed_start_ms;
    uint32_t src_re_adv_count;
    uint32_t deferred_epr_budget_mw;
    uint8_t active_slots_mask;
    uint8_t src_caps_cnt;
#endif

    uint8_t snk_pdo_count;
    uint32_t snk_pdos[4];

#if FASTCHG_ENABLE_PD_EMARKER
    fastchg_cable_info_t cable;
#endif

#if FASTCHG_ENABLE_PD_PPS || FASTCHG_ENABLE_PD_AVS
    pd_pe_dyn_ramp_t dyn_ramp;
#endif
#if FASTCHG_ENABLE_PD_BIST
    uint32_t bist_ts_ms;
    bool bist_active;
#endif
} pd_pe_t;

#define PE_FLAG_CONTRACT    (1u << 0)
#define PE_FLAG_EPR         (1u << 1)
#define PE_FLAG_PPS         (1u << 2)
#define PE_FLAG_AVS         (1u << 3)
#define PE_FLAG_VCONN       (1u << 4)
#define PE_FLAG_KEEP_UFP    (1u << 5)
#define PE_FLAG_AUTO_INTERR (1u << 6)
#define PE_FLAG_BLEED_OK    (1u << 7)

#define PE_DEFER_DATA_RESET_COMPLETE (1u << 0)
#define PE_DEFER_VCONN_PS_RDY        (1u << 1)
#define PE_DEFER_SRC_CAPS            (1u << 2)
#define PE_DEFER_EPR_SRC_CAPS        (1u << 3)
#define PE_DEFER_PR_SWAP_PS_RDY      (1u << 4)
#define PE_DEFER_EPR_ENTER_OK        (1u << 5)

void pd_pe_init(pd_pe_t *pe,
                const fastchg_ucpd_hal_t *ucpd,
                const fastchg_power_ops_t *pwr,
                const fastchg_bms_ops_t *bms,
                const fastchg_cfg_ops_t *cfg,
                const fastchg_time_ops_t *time_ops,
                fastchg_interlock_t *interlock,
                const fastchg_limits_t *limits,
                pd_typec_port_mode_t port_mode);

void pd_pe_tick(pd_pe_t *pe, uint32_t now_ms);
void pd_pe_on_attach(pd_pe_t *pe, fastchg_power_role_t role, fastchg_cc_pin_t polarity);
void pd_pe_on_detach(pd_pe_t *pe);

fastchg_err_t pd_pe_request_power(pd_pe_t *pe, uint32_t mv, uint32_t ma);
fastchg_err_t pd_pe_sink_set_pdos(pd_pe_t *pe, const uint32_t *pdos, uint8_t count);

#if FASTCHG_ENABLE_PD_PPS || FASTCHG_ENABLE_PD_AVS
fastchg_err_t pd_pe_dynamic_adjust(pd_pe_t *pe, uint32_t target_mv, uint32_t target_ma,
                                   uint16_t step_mv, uint16_t interval_ms);
#endif

#if FASTCHG_ENABLE_PD_EPR
fastchg_err_t pd_pe_enter_epr(pd_pe_t *pe);
fastchg_err_t pd_pe_exit_epr(pd_pe_t *pe);
#endif

/* Full USB-PD Control/Data procedures */
fastchg_err_t pd_pe_request_dr_swap(pd_pe_t *pe);
fastchg_err_t pd_pe_request_pr_swap(pd_pe_t *pe);
fastchg_err_t pd_pe_request_vconn_swap(pd_pe_t *pe);
fastchg_err_t pd_pe_trigger_frs(pd_pe_t *pe);
fastchg_err_t pd_pe_send_soft_reset(pd_pe_t *pe);
fastchg_err_t pd_pe_send_hard_reset(pd_pe_t *pe);
fastchg_err_t pd_pe_send_cable_reset(pd_pe_t *pe);
fastchg_err_t pd_pe_send_data_reset(pd_pe_t *pe);
fastchg_err_t pd_pe_send_enter_usb(pd_pe_t *pe, uint32_t eudo);
fastchg_err_t pd_pe_send_gotomin(pd_pe_t *pe);

#if FASTCHG_ENABLE_PD_EMARKER
fastchg_err_t pd_pe_probe_emarker(pd_pe_t *pe, fastchg_sop_t sop);
#endif

#if FASTCHG_ENABLE_PD_EXT_MSGS
fastchg_err_t pd_pe_interrogate_peer(pd_pe_t *pe);
#endif

#if FASTCHG_ENABLE_PD_SOURCE
fastchg_err_t pd_pe_source_set_pdos(pd_pe_t *pe, const uint32_t *pdos, uint8_t count);
fastchg_err_t pd_pe_source_set_power_budget(pd_pe_t *pe, uint32_t max_mw, uint8_t active_slots_mask);
fastchg_err_t pd_pe_source_update_power_budget(pd_pe_t *pe, uint32_t budget_mw,
                                               bool allow_pps, bool allow_spr_avs);
#if FASTCHG_ENABLE_PD_EPR
fastchg_err_t pd_pe_source_broadcast_epr_caps(pd_pe_t *pe, uint32_t budget_mw);
#endif
#endif

fastchg_proto_t pd_pe_active_proto(const pd_pe_t *pe);

#endif
#endif
