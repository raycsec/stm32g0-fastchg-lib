#ifndef FASTCHG_FASTCHG_H
#define FASTCHG_FASTCHG_H

#include "fastchg/config.h"
#include "fastchg/types.h"
#include "fastchg/crc.h"
#include "fastchg/vendor_keys.h"
#include "fastchg/hal_ops.h"
#include "fastchg/interlock.h"
#include "fastchg/trace.h"
#if FASTCHG_ENABLE_PD
#include "fastchg/pd_defs.h"
#include "fastchg/pd_prl.h"
#include "fastchg/pd_typec.h"
#include "fastchg/pd_ext_msgs.h"
#include "fastchg/pd_pe.h"
#endif
#if FASTCHG_ENABLE_DPDM
#include "fastchg/dpdm.h"
#endif
#include "fastchg/vendor.h"
#if FASTCHG_ENABLE_SCANNER
#include "fastchg/proto_scanner.h"
#endif
#if FASTCHG_ENABLE_POLICY
#include "fastchg/policy_arbiter.h"
#endif

typedef union {
#if FASTCHG_ENABLE_XIAOMI
    vendor_xiaomi_ctx_t xiaomi;
#endif
#if FASTCHG_ENABLE_VOOC
    vendor_vooc_ctx_t vooc;
#endif
#if FASTCHG_ENABLE_VIVO
    vendor_vivo_ctx_t vivo;
#endif
#if FASTCHG_ENABLE_SCP
    vendor_scp_ctx_t scp;
#endif
    uint8_t _placeholder;
} fastchg_vendor_arena_t;

typedef struct {
    const fastchg_ucpd_hal_t *ucpd;
    const fastchg_dpdm_hal_t *dpdm_hw;
    const fastchg_power_ops_t *pwr;
    const fastchg_bms_ops_t *bms;
    const fastchg_cfg_ops_t *cfg;
    const fastchg_mux_ops_t *mux;
    const fastchg_time_ops_t *time_ops;
    uint8_t port_mode;
} fastchg_init_t;

typedef struct {
    fastchg_interlock_t interlock;
    fastchg_limits_t limits;
    fastchg_spsc_queue_t isr_q;
#if FASTCHG_ENABLE_PD
    pd_pe_t pe;
#endif
#if FASTCHG_ENABLE_DPDM
    dpdm_engine_t dpdm;
#endif
#if FASTCHG_ENABLE_XIAOMI || FASTCHG_ENABLE_VOOC || FASTCHG_ENABLE_VIVO || FASTCHG_ENABLE_SCP || FASTCHG_ENABLE_UFCS
    fastchg_vendor_keys_t vendor_keys;
#endif
#if FASTCHG_ENABLE_XIAOMI || FASTCHG_ENABLE_VOOC || FASTCHG_ENABLE_VIVO || FASTCHG_ENABLE_SCP
    fastchg_vendor_arena_t vendor_arena;
#endif
#if FASTCHG_ENABLE_SCANNER
    fastchg_scanner_t scanner;
#endif
#if FASTCHG_ENABLE_POLICY
    fastchg_policy_cfg_t policy_cfg;
    fastchg_policy_decision_t last_decision;
#endif
    const fastchg_time_ops_t *time_ops;
    const fastchg_bms_ops_t *bms;
    const fastchg_power_ops_t *pwr;
#if FASTCHG_ENABLE_PLUGIN_API
    const void *ext_plugin;
    bool ext_plugin_active;
#endif
#if FASTCHG_ENABLE_TRACE
    fastchg_trace_cb_t trace_cb;
    void *trace_ctx;
#endif
#if FASTCHG_ENABLE_WIRE_OBSERVER
    void (*wire_obs_cb)(void *, const void *);
    void *wire_obs_ctx;
    uint32_t dpdm_tx_cnt;
    uint32_t dpdm_rx_cnt;
    uint16_t last_tx_header;
    uint16_t last_tx_len;
    uint16_t last_rx_header;
    uint16_t last_rx_len;
    uint8_t  last_tx_sop;
    uint8_t  last_tx_msg_type;
    uint8_t  last_tx_bus;
    uint8_t  last_rx_sop;
    uint8_t  last_rx_msg_type;
    uint8_t  last_rx_bus;
#endif
    bool initialized;
} fastchg_ctx_t;

FASTCHG_STATIC_ASSERT(sizeof(fastchg_vendor_arena_t) <= 64u, vendor_arena_compact);

fastchg_err_t fastchg_init(fastchg_ctx_t *ctx, const fastchg_init_t *init);
void fastchg_tick(fastchg_ctx_t *ctx);
void fastchg_poll(fastchg_ctx_t *ctx, uint32_t now_ms);
uint32_t fastchg_next_wakeup_ms(const fastchg_ctx_t *ctx, uint32_t now_ms);
bool fastchg_isr_push(fastchg_ctx_t *ctx, uint8_t ev_type, uint16_t arg0, uint8_t arg1, uint32_t now_ms);
#if FASTCHG_ENABLE_TRACE
void fastchg_set_trace_cb(fastchg_ctx_t *ctx, fastchg_trace_cb_t cb, void *user_ctx);
#endif

/* Global & Per-Role Voltage / Current / Power Limits API (Enforced across ALL protocols) */
fastchg_err_t fastchg_set_limits(fastchg_ctx_t *ctx, const fastchg_limits_t *limits);
fastchg_err_t fastchg_get_limits(const fastchg_ctx_t *ctx, fastchg_limits_t *out);

#if FASTCHG_ENABLE_XIAOMI || FASTCHG_ENABLE_VOOC || FASTCHG_ENABLE_VIVO || FASTCHG_ENABLE_SCP || FASTCHG_ENABLE_UFCS
void fastchg_set_vendor_keys(fastchg_ctx_t *ctx, const fastchg_vendor_keys_t *keys);
#endif
#if FASTCHG_ENABLE_XIAOMI || FASTCHG_ENABLE_VOOC || FASTCHG_ENABLE_VIVO || FASTCHG_ENABLE_SCP
fastchg_err_t fastchg_vendor_acquire(fastchg_ctx_t *ctx, fastchg_arena_owner_t owner);
void fastchg_vendor_release(fastchg_ctx_t *ctx);
#endif

/* Unified dynamic voltage/current adjustment across ALL active protocols (PD AVS/PPS, UFCS, QC3/3+, Vendor, Plugin) */
fastchg_err_t fastchg_dynamic_adjust(fastchg_ctx_t *ctx, uint32_t target_mv, uint32_t target_ma,
                                     uint16_t step_mv, uint16_t interval_ms);

fastchg_err_t fastchg_source_set_power_budget(fastchg_ctx_t *ctx, uint32_t max_mw, uint8_t active_slots_mask);
fastchg_err_t fastchg_switch_mux_to_hub(fastchg_ctx_t *ctx);

#if FASTCHG_ENABLE_SCANNER
fastchg_err_t fastchg_scan_charger(fastchg_ctx_t *ctx, fastchg_charger_report_t *out);
#endif
#if FASTCHG_ENABLE_POLICY
fastchg_err_t fastchg_run_policy(fastchg_ctx_t *ctx, fastchg_policy_decision_t *out);
#endif

#endif
