#ifndef FASTCHG_API_H
#define FASTCHG_API_H

#include <stdint.h>
#include <stdbool.h>
#include "fastchg/fastchg.h"

/* =========================================================================
 * Unified High-Level SDK API (Protocol-Agnostic Profiles, Broadcast,
 * Full Spec Parity, Extensible Plugin Hook, Session Info & Wire Telemetry)
 * ========================================================================= */

typedef enum {
    FASTCHG_BUS_CC = 0,
    FASTCHG_BUS_DPDM = 1,
    FASTCHG_BUS_VBUS = 2
} fastchg_bus_t;

typedef enum {
    FASTCHG_DIR_TX = 0,
    FASTCHG_DIR_RX = 1
} fastchg_dir_t;

typedef enum {
    FASTCHG_PROF_FIXED = 0,
    FASTCHG_PROF_PPS,
    FASTCHG_PROF_SPR_AVS,
    FASTCHG_PROF_EPR_AVS,
    FASTCHG_PROF_BATTERY,
    FASTCHG_PROF_VARIABLE,
    FASTCHG_PROF_UFCS,
    FASTCHG_PROF_QC3,
    FASTCHG_PROF_VENDOR
} fastchg_profile_kind_t;

/* Protocol-agnostic power profile descriptor (for unified fixed/programmable query & request) */
typedef struct {
    uint8_t  slot_idx;      /* 1-based index */
    uint8_t  proto;         /* fastchg_proto_t */
    uint8_t  kind;          /* fastchg_profile_kind_t */
    uint8_t  flags;         /* bit0=epr_required, bit1=auth_required, bit2=cable_5a_required */
    uint16_t min_mv;
    uint16_t max_mv;
    uint16_t min_ma;
    uint16_t max_ma;
    uint16_t step_mv;
    uint16_t step_ma;
    uint32_t max_mw;
} fastchg_power_profile_t;

#define FASTCHG_PROF_FLAG_EPR     (1u << 0)
#define FASTCHG_PROF_FLAG_AUTH    (1u << 1)
#define FASTCHG_PROF_FLAG_CBL_5A  (1u << 2)

/* Unified Source-Mode Broadcast Configuration (PD SPR/EPR/PPS/AVS + UFCS + D+/D- Legacy) */
typedef struct {
    uint32_t budget_mw;         /* Total port power budget (mW) */
    uint8_t  fixed_count;       /* Optional explicit fixed rails (0 = auto from budget) */
    uint16_t fixed_mv[7];
    uint16_t fixed_ma[7];
    bool     enable_pps;
    bool     enable_spr_avs;
    bool     enable_epr;        /* Broadcast 28/36/48V + EPR AVS if budget >= 100W */
    bool     enable_ufcs_src;   /* Also push UFCS 2.0 PowerChange / enable UFCS Source */
    fastchg_proto_t dpdm_adv;   /* Optional legacy D+/D- advertisement (NONE/DCP/Apple/Samsung/QC2/QC3/UFCS2) */
} fastchg_broadcast_cfg_t;

/* Complete wire-level TX/RX message record (CC + D+/D- + VBUS) */
typedef struct {
    uint32_t timestamp_ms;
    uint8_t  dir;           /* fastchg_dir_t: TX or RX */
    uint8_t  bus;           /* fastchg_bus_t: CC / DPDM / VBUS */
    uint8_t  proto;         /* fastchg_proto_t */
    uint8_t  sop;           /* fastchg_sop_t (for CC bus) */
    uint8_t  msg_type;      /* PD msg type / UFCS cmd / Vendor cmd / QC event */
    bool     is_extended;
    uint16_t header;        /* Raw 16-bit header when applicable */
    uint16_t len;           /* Payload/frame length in bytes */
    const uint8_t *payload; /* Zero-copy pointer valid during callback */
} fastchg_wire_msg_t;

typedef void (*fastchg_wire_observer_fn)(void *user_ctx, const fastchg_wire_msg_t *msg);

typedef struct {
    fastchg_wire_observer_fn on_wire_msg;
    void *user_ctx;
} fastchg_observer_t;

/* Extensible Third-Party / Custom Protocol Plugin Descriptor */
typedef struct {
    const char *name;
    fastchg_proto_t proto_id;
    fastchg_err_t (*start)(void *plugin_ctx, fastchg_ctx_t *fc, uint32_t now_ms);
    fastchg_err_t (*set_vi)(void *plugin_ctx, fastchg_ctx_t *fc, uint32_t mv, uint32_t ma);
    void (*tick)(void *plugin_ctx, fastchg_ctx_t *fc, uint32_t now_ms);
    void (*stop)(void *plugin_ctx, fastchg_ctx_t *fc);
    void *plugin_ctx;
} fastchg_plugin_t;

/* Complete snapshot of active protocol, requested/negotiated parameters, peer, cable & interlock */
typedef struct {
    fastchg_proto_t active_proto;
    fastchg_power_role_t power_role;
    fastchg_data_role_t data_role;
    fastchg_cc_pin_t cc_polarity;
    fastchg_rp_level_t rp_detected;
    bool attached;
    bool explicit_contract;
    bool epr_active;
    bool pps_active;
    bool avs_active;
    bool vconn_on;
    uint8_t active_pdo_pos;
    uint16_t requested_mv;
    uint16_t requested_ma;
    uint16_t contract_mv;
    uint16_t contract_ma;
    uint32_t contract_mw;
    uint32_t last_rdo_sent;
    uint32_t last_rdo_pdo;
    uint32_t last_enter_usb_eudo;
    fastchg_limits_t limits;
    uint16_t active_locks;
    uint16_t interlock_violations;
    fastchg_arena_owner_t active_arena_owner;
    fastchg_cable_info_t cable;
    fastchg_peer_info_t peer;
} fastchg_session_info_t;

/* Aggregate TX/RX packet statistics & last-sent / last-received metadata */
typedef struct {
    uint32_t pd_tx_ok;
    uint32_t pd_tx_retries;
    uint32_t pd_rx_ok;
    uint32_t pd_rx_err;
    uint32_t dpdm_tx_cnt;
    uint32_t dpdm_rx_cnt;
    uint32_t src_re_adv_count;
    uint16_t last_tx_header;
    uint16_t last_tx_len;
    uint8_t  last_tx_sop;
    uint8_t  last_tx_msg_type;
    uint8_t  last_tx_bus;
    uint16_t last_rx_header;
    uint16_t last_rx_len;
    uint8_t  last_rx_sop;
    uint8_t  last_rx_msg_type;
    uint8_t  last_rx_bus;
} fastchg_txrx_stats_t;

/* --- 1. Unified Profiles, Broadcast, Session Info, Limits & Wire Observer --- */
void fastchg_api_set_observer(fastchg_ctx_t *ctx, const fastchg_observer_t *obs);
fastchg_err_t fastchg_api_get_session_info(const fastchg_ctx_t *ctx, fastchg_session_info_t *out);
fastchg_err_t fastchg_api_get_txrx_stats(const fastchg_ctx_t *ctx, fastchg_txrx_stats_t *out);
fastchg_err_t fastchg_api_get_peer_profiles(const fastchg_ctx_t *ctx, fastchg_power_profile_t *out_list,
                                            uint8_t max_count, uint8_t *out_count);
fastchg_err_t fastchg_api_get_local_profiles(const fastchg_ctx_t *ctx, fastchg_power_profile_t *out_list,
                                             uint8_t max_count, uint8_t *out_count);
fastchg_err_t fastchg_api_request_profile(fastchg_ctx_t *ctx, const fastchg_power_profile_t *prof,
                                          uint32_t target_mv, uint32_t target_ma);
fastchg_err_t fastchg_api_source_advertise(fastchg_ctx_t *ctx, const fastchg_broadcast_cfg_t *cfg);
fastchg_err_t fastchg_api_source_set_power_budget(fastchg_ctx_t *ctx, uint32_t max_mw, uint8_t active_slots_mask);
fastchg_err_t fastchg_api_set_limits(fastchg_ctx_t *ctx, const fastchg_limits_t *limits);
fastchg_err_t fastchg_api_get_limits(const fastchg_ctx_t *ctx, fastchg_limits_t *out);
fastchg_err_t fastchg_api_dynamic_adjust(fastchg_ctx_t *ctx, uint32_t target_mv, uint32_t target_ma,
                                         uint16_t step_mv, uint16_t interval_ms);
fastchg_err_t fastchg_api_set_fault_latch(fastchg_ctx_t *ctx, bool latched);
fastchg_err_t fastchg_api_switch_mux_to_hub(fastchg_ctx_t *ctx);

/* --- 2. Extensible Custom Protocol Plugin Registration --- */
fastchg_err_t fastchg_api_register_plugin(fastchg_ctx_t *ctx, const fastchg_plugin_t *plugin);
fastchg_err_t fastchg_api_plugin_start(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_plugin_set_vi(fastchg_ctx_t *ctx, uint32_t mv, uint32_t ma);
void fastchg_api_plugin_stop(fastchg_ctx_t *ctx);

/* --- 3. Full USB-PD 2.0/3.0/3.1/3.2/3.3 Upper-Layer API --- */
#if FASTCHG_ENABLE_PD
fastchg_err_t fastchg_api_pd_request(fastchg_ctx_t *ctx, uint32_t mv, uint32_t ma);
fastchg_err_t fastchg_api_pd_request_battery_mw(fastchg_ctx_t *ctx, uint8_t pdo_pos, uint32_t op_mw, uint32_t max_mw);
fastchg_err_t fastchg_api_pd_dr_swap(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_pd_pr_swap(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_pd_vconn_swap(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_pd_frs(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_pd_soft_reset(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_pd_hard_reset(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_pd_cable_reset(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_pd_data_reset(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_pd_gotomin(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_pd_ping(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_pd_enter_usb(fastchg_ctx_t *ctx, uint32_t eudo);
fastchg_err_t fastchg_api_pd_bist_carrier(fastchg_ctx_t *ctx, bool enable);
fastchg_err_t fastchg_api_pd_set_sink_pdos(fastchg_ctx_t *ctx, const uint32_t *pdos, uint8_t count);
fastchg_err_t fastchg_api_pd_send_svdm(fastchg_ctx_t *ctx, fastchg_sop_t sop, uint16_t svid,
                                       uint8_t obj_pos, uint8_t cmd);
fastchg_err_t fastchg_api_pd_send_uvdm(fastchg_ctx_t *ctx, fastchg_sop_t sop,
                                       const uint32_t *vdos, uint8_t count);
#if FASTCHG_ENABLE_PD_EPR
fastchg_err_t fastchg_api_pd_enter_epr(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_pd_exit_epr(fastchg_ctx_t *ctx);
#endif
#if FASTCHG_ENABLE_PD_EMARKER
fastchg_err_t fastchg_api_pd_query_emarker(fastchg_ctx_t *ctx, fastchg_sop_t sop);
#endif
#if FASTCHG_ENABLE_PD_EXT_MSGS
fastchg_err_t fastchg_api_pd_query_peer_all(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_pd_query_scedb(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_pd_query_skedb(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_pd_query_status(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_pd_query_pps_status(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_pd_query_bat_cap(fastchg_ctx_t *ctx, uint8_t slot);
fastchg_err_t fastchg_api_pd_query_bat_status(fastchg_ctx_t *ctx, uint8_t slot);
fastchg_err_t fastchg_api_pd_query_manuf_info(fastchg_ctx_t *ctx, fastchg_sop_t sop, uint8_t target, uint8_t ref);
fastchg_err_t fastchg_api_pd_query_country_codes(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_pd_query_country_info(fastchg_ctx_t *ctx, uint16_t alpha2_code);
fastchg_err_t fastchg_api_pd_query_source_info(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_pd_query_revision(fastchg_ctx_t *ctx, fastchg_sop_t sop);
fastchg_err_t fastchg_api_pd_send_alert(fastchg_ctx_t *ctx, uint32_t ado_bits, uint8_t fixed_mask, uint8_t hotswap_mask);
fastchg_err_t fastchg_api_pd_send_vdedb(fastchg_ctx_t *ctx, uint32_t vdm_hdr, const uint8_t *payload, uint16_t len);
fastchg_err_t fastchg_api_pd_send_security(fastchg_ctx_t *ctx, const uint8_t *data, uint16_t len);
fastchg_err_t fastchg_api_pd_send_fw_update(fastchg_ctx_t *ctx, const uint8_t *data, uint16_t len);
#endif
#if FASTCHG_ENABLE_PD_SOURCE
fastchg_err_t fastchg_api_pd_source_set_pdos(fastchg_ctx_t *ctx, const uint32_t *pdos, uint8_t count);
fastchg_err_t fastchg_api_pd_source_update_budget(fastchg_ctx_t *ctx, uint32_t budget_mw,
                                                  bool allow_pps, bool allow_spr_avs);
#if FASTCHG_ENABLE_PD_EPR
fastchg_err_t fastchg_api_pd_source_broadcast_epr(fastchg_ctx_t *ctx, uint32_t budget_mw);
#endif
#endif
#endif

/* --- 4. Full D+/D- & VBUS Upper-Layer API --- */
#if FASTCHG_ENABLE_DPDM
fastchg_err_t fastchg_api_dpdm_reset(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_dpdm_source_start(fastchg_ctx_t *ctx, fastchg_proto_t adv_proto);
#if FASTCHG_ENABLE_BC12_LEGACY
fastchg_err_t fastchg_api_bc12_detect(fastchg_ctx_t *ctx);
#endif
#if FASTCHG_ENABLE_QC
fastchg_err_t fastchg_api_qc_start(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_qc2_set_mv(fastchg_ctx_t *ctx, uint32_t mv);
fastchg_err_t fastchg_api_qc3_set_mv(fastchg_ctx_t *ctx, uint32_t mv, bool is_qc3_plus);
fastchg_err_t fastchg_api_qc_source_pulse(fastchg_ctx_t *ctx, bool inc, bool is_qc3_plus);
#endif
#if FASTCHG_ENABLE_UFCS
fastchg_err_t fastchg_api_ufcs_start(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_ufcs_authenticate(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_ufcs_request(fastchg_ctx_t *ctx, uint32_t mv, uint32_t ma);
fastchg_err_t fastchg_api_ufcs_query_info(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_ufcs_exit(fastchg_ctx_t *ctx);
fastchg_err_t fastchg_api_ufcs_source_push_power_change(fastchg_ctx_t *ctx, uint32_t max_mv, uint32_t max_ma);
#endif
#if FASTCHG_ENABLE_AFC_FCP
fastchg_err_t fastchg_api_afc_set_mv(fastchg_ctx_t *ctx, uint32_t mv);
fastchg_err_t fastchg_api_fcp_set_mv(fastchg_ctx_t *ctx, uint32_t mv);
#endif
#if FASTCHG_ENABLE_MTK_PE
fastchg_err_t fastchg_api_mtk_pe_set_mv(fastchg_ctx_t *ctx, uint32_t mv, bool pe20);
#endif
#endif

/* --- 5. Unified Proprietary Vendor Upper-Layer API --- */
#if FASTCHG_ENABLE_XIAOMI || FASTCHG_ENABLE_VOOC || FASTCHG_ENABLE_VIVO || FASTCHG_ENABLE_SCP
fastchg_err_t fastchg_api_vendor_start(fastchg_ctx_t *ctx, fastchg_proto_t vendor_proto);
fastchg_err_t fastchg_api_vendor_set_vi(fastchg_ctx_t *ctx, uint32_t mv, uint32_t ma);
void fastchg_api_vendor_stop(fastchg_ctx_t *ctx);
#endif

#endif
