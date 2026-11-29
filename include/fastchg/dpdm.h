#ifndef FASTCHG_DPDM_H
#define FASTCHG_DPDM_H

#include <stdint.h>
#include <stdbool.h>
#include "fastchg/types.h"
#include "fastchg/hal_ops.h"
#include "fastchg/interlock.h"
#include "fastchg/vendor_keys.h"

#if FASTCHG_ENABLE_DPDM

#define UFCS_SYNC_BYTE          0xAAu
#define UFCS_ADDR_SOURCE        0x01u
#define UFCS_ADDR_SINK          0x02u
#define UFCS_ADDR_CABLE         0x03u
#define UFCS_VER_1_0            0x01u
#define UFCS_VER_2_0            0x02u
#define UFCS_MTYPE_CTRL         0x00u
#define UFCS_MTYPE_DATA         0x01u
#define UFCS_MTYPE_VENDOR       0x02u

#define UFCS_CTRL_PING          0x00u
#define UFCS_CTRL_ACK           0x01u
#define UFCS_CTRL_NCK           0x02u
#define UFCS_CTRL_ACCEPT        0x03u
#define UFCS_CTRL_SOFT_RESET    0x04u
#define UFCS_CTRL_POWER_READY   0x05u
#define UFCS_CTRL_GET_OUT_CAP   0x06u
#define UFCS_CTRL_GET_SRC_INFO  0x07u
#define UFCS_CTRL_GET_SNK_INFO  0x08u
#define UFCS_CTRL_GET_CABLE     0x09u
#define UFCS_CTRL_GET_DEV_INFO  0x0Au
#define UFCS_CTRL_GET_ERR_INFO  0x0Bu
#define UFCS_CTRL_EXIT          0x0Fu

#define UFCS_DATA_OUT_CAP       0x01u
#define UFCS_DATA_REQUEST       0x02u
#define UFCS_DATA_SRC_INFO      0x03u
#define UFCS_DATA_SNK_INFO      0x04u
#define UFCS_DATA_CABLE_INFO    0x05u
#define UFCS_DATA_DEV_INFO      0x06u
#define UFCS_DATA_ERR_INFO      0x07u
#define UFCS_DATA_CFG_WDT       0x08u
#define UFCS_DATA_REFUSE        0x09u
#define UFCS_DATA_VERIFY_REQ    0x0Au
#define UFCS_DATA_VERIFY_RESP   0x0Bu
#define UFCS_DATA_POWER_CHANGE  0x0Cu

typedef enum {
    DPDM_STATE_IDLE = 0,
    DPDM_STATE_BC12_PRI_WAIT,
    DPDM_STATE_BC12_SEC_WAIT,
    DPDM_STATE_QC_HOLD_WAIT,
    DPDM_STATE_QC_READY,
    DPDM_STATE_UFCS_ACTIVE,
    DPDM_STATE_AFC_ACTIVE,
    DPDM_STATE_FCP_ACTIVE,
    DPDM_STATE_MTK_PE_PULSING,
    DPDM_STATE_MTK_PE_ACTIVE,
    DPDM_STATE_SRC_LEGACY_ADV,
    DPDM_STATE_SRC_UFCS_ACTIVE,
    DPDM_STATE_SRC_BC12_DCP,
    DPDM_STATE_SRC_QC_READY
} dpdm_state_t;

typedef struct {
    bool continuous;
    bool is_qc3_plus;
    int16_t pulses_pending;
    uint32_t last_pulse_ms;
    uint32_t qc_hold_start_ms;
    bool dm_mirrored;
} dpdm_qc_overlay_t;

typedef struct {
    uint8_t ver;
    uint8_t msg_num;
    uint8_t cap_count;
    uint8_t hb_fail_cnt;
    bool authenticated;
    uint16_t wdt_ms;
    uint16_t cable_max_ma;
    uint16_t dev_vid;
    uint32_t wdt_ts_ms;
    fastchg_ufcs_cap_t caps[FASTCHG_MAX_UFCS_CAPS];
} dpdm_ufcs_overlay_t;

typedef struct {
    bool is_pe20;
    bool step_down;
    uint8_t pulse_idx;
    uint8_t pulse_total;
    uint8_t pe20_code;
    uint32_t next_pulse_ms;
} dpdm_mtk_pe_overlay_t;

typedef union {
#if FASTCHG_ENABLE_QC
    dpdm_qc_overlay_t qc;
#endif
#if FASTCHG_ENABLE_UFCS
    dpdm_ufcs_overlay_t ufcs;
#endif
#if FASTCHG_ENABLE_MTK_PE
    dpdm_mtk_pe_overlay_t mtk_pe;
#endif
    uint8_t _placeholder;
} dpdm_proto_overlay_t;

typedef struct {
    const fastchg_dpdm_hal_t *hw;
    const fastchg_power_ops_t *pwr;
    const fastchg_mux_ops_t *mux;
    const fastchg_time_ops_t *time_ops;
    fastchg_interlock_t *interlock;
    const fastchg_limits_t *limits;
    const fastchg_vendor_keys_t *keys;

    uint8_t role;
    uint8_t state;
    uint8_t active_proto;
    uint8_t src_adv_proto;
    uint16_t current_mv;
    uint16_t current_ma;
    uint16_t target_mv;
    uint16_t target_ma;
    uint32_t state_ts_ms;
    dpdm_proto_overlay_t ov;
} dpdm_engine_t;

void dpdm_init(dpdm_engine_t *eng,
               const fastchg_dpdm_hal_t *hw,
               const fastchg_power_ops_t *pwr,
               const fastchg_mux_ops_t *mux,
               const fastchg_time_ops_t *time_ops,
               fastchg_interlock_t *interlock,
               const fastchg_limits_t *limits,
               const fastchg_vendor_keys_t *keys);

void dpdm_reset(dpdm_engine_t *eng);
void dpdm_tick(dpdm_engine_t *eng, uint32_t now_ms);

#if FASTCHG_ENABLE_BC12_LEGACY
fastchg_err_t dpdm_sink_start_bc12(dpdm_engine_t *eng);
#endif

#if FASTCHG_ENABLE_QC
fastchg_err_t dpdm_sink_start_qc(dpdm_engine_t *eng);
fastchg_err_t dpdm_sink_qc2_set_mv(dpdm_engine_t *eng, uint32_t mv);
fastchg_err_t dpdm_sink_qc3_set_mv(dpdm_engine_t *eng, uint32_t mv, bool is_qc3_plus);
/* Source-mode QC 3.0 / 3+ continuous pulse responder (clamped by limits.source_max_mv) */
fastchg_err_t dpdm_source_on_qc_pulse(dpdm_engine_t *eng, bool inc, bool is_qc3_plus);
#endif

#if FASTCHG_ENABLE_UFCS
fastchg_err_t dpdm_sink_ufcs_handshake(dpdm_engine_t *eng);
fastchg_err_t dpdm_sink_ufcs_authenticate(dpdm_engine_t *eng); /* Unlocks >40W with ufcs_key */
fastchg_err_t dpdm_sink_ufcs_request(dpdm_engine_t *eng, uint32_t mv, uint32_t ma);
fastchg_err_t dpdm_sink_ufcs_query_info(dpdm_engine_t *eng);
fastchg_err_t dpdm_sink_ufcs_exit(dpdm_engine_t *eng);
fastchg_err_t dpdm_source_handle_ufcs_rx(dpdm_engine_t *eng, const uint8_t *frame, uint16_t len);
fastchg_err_t dpdm_source_ufcs_push_power_change(dpdm_engine_t *eng, uint32_t max_mv, uint32_t max_ma);
uint16_t dpdm_ufcs_encode_frame(uint8_t *out, uint16_t max_len, uint8_t dev_addr,
                                uint8_t msg_num, uint8_t ver, uint8_t mtype,
                                uint8_t cmd, const uint8_t *payload, uint8_t plen);
fastchg_err_t dpdm_ufcs_decode_frame(const uint8_t *in, uint16_t len, uint8_t *dev_addr,
                                     uint8_t *msg_num, uint8_t *ver, uint8_t *mtype,
                                     uint8_t *cmd, const uint8_t **payload, uint8_t *plen);
#endif

#if FASTCHG_ENABLE_AFC_FCP
fastchg_err_t dpdm_sink_afc_request(dpdm_engine_t *eng, uint32_t mv);
fastchg_err_t dpdm_sink_fcp_request(dpdm_engine_t *eng, uint32_t mv);
#endif

#if FASTCHG_ENABLE_MTK_PE
fastchg_err_t dpdm_sink_mtk_pe_request(dpdm_engine_t *eng, uint32_t mv, bool pe20);
#endif

fastchg_err_t dpdm_source_start(dpdm_engine_t *eng, fastchg_proto_t adv_proto);

#endif
#endif
