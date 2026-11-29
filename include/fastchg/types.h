#ifndef FASTCHG_TYPES_H
#define FASTCHG_TYPES_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "fastchg/config.h"

typedef enum {
    FASTCHG_OK = 0,
    FASTCHG_ERR_INVALID_ARG = -1,
    FASTCHG_ERR_NOT_READY = -2,
    FASTCHG_ERR_BUSY = -3,
    FASTCHG_ERR_TIMEOUT = -4,
    FASTCHG_ERR_CRC = -5,
    FASTCHG_ERR_NO_SUPPORT = -6,
    FASTCHG_ERR_REJECTED = -7,
    FASTCHG_ERR_OVERFLOW = -8,
    FASTCHG_ERR_HW_FAULT = -9,
    FASTCHG_ERR_CABLE_LIMIT = -10,
    FASTCHG_ERR_KEY_NOT_SET = -11,
    FASTCHG_ERR_AUTH_FAIL = -12,
    FASTCHG_ERR_DETACHED = -13,
    FASTCHG_ERR_PROTOCOL = -14,
    FASTCHG_ERR_INTERLOCK = -15
} fastchg_err_t;

typedef enum {
    FASTCHG_PROTO_NONE = 0,
    FASTCHG_PROTO_TYPEC_DEFAULT,
    FASTCHG_PROTO_TYPEC_1P5A,
    FASTCHG_PROTO_TYPEC_3P0A,
    FASTCHG_PROTO_PD_2_0,
    FASTCHG_PROTO_PD_3_0,
    FASTCHG_PROTO_PD_3_1_EPR,
    FASTCHG_PROTO_PD_3_2_AVS,
    FASTCHG_PROTO_PD_3_3_AVS,
    FASTCHG_PROTO_PPS,
    FASTCHG_PROTO_QC4_4PLUS,
    FASTCHG_PROTO_QC5_5PLUS,
    FASTCHG_PROTO_SAMSUNG_SFC,
    FASTCHG_PROTO_SAMSUNG_SFC2,
    FASTCHG_PROTO_BC12_SDP,
    FASTCHG_PROTO_BC12_CDP,
    FASTCHG_PROTO_BC12_DCP,
    FASTCHG_PROTO_APPLE_2P4A,
    FASTCHG_PROTO_SAMSUNG_2A,
    FASTCHG_PROTO_QC2_0,
    FASTCHG_PROTO_QC3_0,
    FASTCHG_PROTO_QC3_PLUS,
    FASTCHG_PROTO_UFCS_1_0,
    FASTCHG_PROTO_UFCS_2_0,
    FASTCHG_PROTO_AFC,
    FASTCHG_PROTO_FCP,
    FASTCHG_PROTO_MTK_PE_1_1,
    FASTCHG_PROTO_MTK_PE_2_0,
    FASTCHG_PROTO_XIAOMI_VDM,
    FASTCHG_PROTO_OPPO_VOOC,
    FASTCHG_PROTO_OPPO_SUPERVOOC,
    FASTCHG_PROTO_VIVO_FC,
    FASTCHG_PROTO_HUAWEI_SCP
} fastchg_proto_t;

typedef enum {
    FASTCHG_ROLE_SINK = 0,
    FASTCHG_ROLE_SOURCE = 1
} fastchg_power_role_t;

typedef enum {
    FASTCHG_DATA_UFP = 0,
    FASTCHG_DATA_DFP = 1
} fastchg_data_role_t;

typedef enum {
    FASTCHG_CC_NONE = 0,
    FASTCHG_CC1 = 1,
    FASTCHG_CC2 = 2
} fastchg_cc_pin_t;

typedef enum {
    FASTCHG_RP_NONE = 0,
    FASTCHG_RP_DEFAULT = 1,
    FASTCHG_RP_1P5A = 2,
    FASTCHG_RP_3P0A = 3
} fastchg_rp_level_t;

typedef enum {
    FASTCHG_PDO_FIXED = 0,
    FASTCHG_PDO_BATTERY = 1,
    FASTCHG_PDO_VARIABLE = 2,
    FASTCHG_PDO_SPR_PPS = 3,
    FASTCHG_PDO_EPR_AVS = 4,
    FASTCHG_PDO_SPR_AVS = 5
} fastchg_pdo_kind_t;

/* Global & Per-Role Voltage / Current / Power Safety Limits (Applied across ALL protocols) */
typedef struct {
    uint16_t sink_min_mv;       /* Default 3300 mV */
    uint16_t sink_max_mv;       /* Default 48000 mV (clamped by cable & protocol) */
    uint16_t sink_max_ma;       /* Default 6000 mA */
    uint32_t sink_max_mw;       /* Default 240000 mW */
    uint16_t source_max_mv;     /* Default 20000 mV (up to 48000 mV for EPR Source) */
    uint16_t source_max_ma;     /* Default 5000 mA */
    uint32_t source_max_mw;     /* Default 100000 mW (up to 240000 mW for EPR Source) */
    uint16_t slew_mv_per_ms;    /* Default 15 mV/ms */
} fastchg_limits_t;

typedef struct {
    uint32_t raw;
    uint16_t min_mv;
    uint16_t max_mv;
    uint16_t max_ma;
    uint16_t max_ma_hi;
    uint16_t pdp_w;
    uint8_t  pos;
    uint8_t  kind;
    uint8_t  flags;
} fastchg_pdo_info_t;

#define FASTCHG_PDO_FLAG_EPR      (1u << 0)
#define FASTCHG_PDO_FLAG_PPS_LIM  (1u << 1)

typedef struct {
    uint32_t revision_rmdo;
    uint16_t vid;
    uint16_t pid;
    uint16_t max_ma;
    uint16_t max_mv;
    uint16_t svids[2];
    uint32_t modes[2];
    uint8_t  flags;
    uint8_t  usb_speed;
    uint8_t  latency_code;
    uint8_t  svid_count;
    uint8_t  mode_count;
    char     manufacturer[16];
} fastchg_cable_info_t;

#define FASTCHG_CBL_PRESENT   (1u << 0)
#define FASTCHG_CBL_VERIFIED  (1u << 1)
#define FASTCHG_CBL_ACTIVE    (1u << 2)
#define FASTCHG_CBL_EPR       (1u << 3)
#define FASTCHG_CBL_RETIMER   (1u << 4)
#define FASTCHG_CBL_REDRIVER  (1u << 5)

typedef struct {
    uint32_t xid;
    uint16_t vid;
    uint16_t pid;
    uint16_t pps_out_mv;
    uint16_t pps_out_ma;
    int16_t  temp_deci_c;
    uint16_t country_codes[2];
    uint8_t  fw_rev;
    uint8_t  hw_rev;
    uint8_t  pdp_w;
    uint8_t  max_pdp_w;
    uint8_t  present_pdp_w;
    uint8_t  reported_pdp_w;
    uint8_t  pd_rev_major;
    uint8_t  pd_rev_minor;
    uint8_t  pd_ver_major;
    uint8_t  pd_ver_minor;
    uint8_t  event_flags;
    uint8_t  temp_status;
    uint8_t  pps_flags;
    uint8_t  country_count;
    uint8_t  country_info_len;
    uint8_t  flags;
    uint8_t  country_info[8];
    char     manufacturer[16];
} fastchg_peer_info_t;

#define FASTCHG_PEER_SHARED_CAP (1u << 0)

typedef struct {
    uint16_t vid;
    uint16_t pid;
    uint16_t design_cap_dwh;
    uint16_t full_cap_dwh;
    uint16_t rem_cap_dwh;
    uint16_t voltage_mv;
    int16_t  current_ma;
    int16_t  temp_deci_c;
    uint16_t cycle_count;
    uint16_t cell_delta_mv;
    uint8_t  flags;
    char     serial[12];
} fastchg_battery_info_t;

#define FASTCHG_BAT_PRESENT     (1u << 0)
#define FASTCHG_BAT_CHARGING    (1u << 1)
#define FASTCHG_BAT_DISCHARGING (1u << 2)
#define FASTCHG_BAT_IDLE        (1u << 3)
#define FASTCHG_BAT_HOT_SWAP    (1u << 4)

typedef struct {
    uint16_t min_mv;
    uint16_t max_mv;
    uint16_t min_ma;
    uint16_t max_ma;
    uint8_t  mode_idx;
    uint8_t  step_mv;
    uint8_t  step_ma;
} fastchg_ufcs_cap_t;

typedef struct {
    uint64_t proto_mask;
    uint32_t max_power_mw;
    uint16_t vendor_max_mv;
    uint16_t vendor_max_ma;
    uint8_t  best_proto;
    uint8_t  rp_level;
    uint8_t  pdo_count;
    uint8_t  ufcs_cap_count;
    fastchg_pdo_info_t pdos[FASTCHG_MAX_PDOS];
    fastchg_ufcs_cap_t ufcs_caps[FASTCHG_MAX_UFCS_CAPS];
    fastchg_peer_info_t peer;
    fastchg_cable_info_t cable;
} fastchg_charger_report_t;

static inline uint64_t fastchg_proto_bit(uint32_t p) {
    return (p < 64u) ? ((uint64_t)1u << (p & 63u)) : (uint64_t)0u;
}
#define FASTCHG_PROTO_BIT(p) fastchg_proto_bit((uint32_t)(p))

static inline void fastchg_limits_default(fastchg_limits_t *lim) {
    if (!lim) { return; }
    lim->sink_min_mv = 3300u;
    lim->sink_max_mv = 48000u;
    lim->sink_max_ma = 6000u;
    lim->sink_max_mw = 240000u;
    lim->source_max_mv = 20000u;
    lim->source_max_ma = 5000u;
    lim->source_max_mw = 100000u;
    lim->slew_mv_per_ms = 15u;
}

static inline void fastchg_clamp_sink_vi(const fastchg_limits_t *lim, uint32_t *mv, uint32_t *ma) {
    if (!lim || !mv || !ma) { return; }
    if (*mv < lim->sink_min_mv) { *mv = lim->sink_min_mv; }
    if (lim->sink_max_mv > 0u && *mv > lim->sink_max_mv) { *mv = lim->sink_max_mv; }
    if (lim->sink_max_ma > 0u && *ma > lim->sink_max_ma) { *ma = lim->sink_max_ma; }
    if (lim->sink_max_mw > 0u && *mv > 0u && (((uint64_t)(*mv) * (uint64_t)(*ma)) / 1000u) > lim->sink_max_mw) {
        *ma = (uint32_t)(((uint64_t)lim->sink_max_mw * 1000u) / (*mv));
    }
}


#define FASTCHG_WAIT_FOREVER    0xFFFFFFFFu
#ifndef FASTCHG_ISR_QUEUE_SIZE
#define FASTCHG_ISR_QUEUE_SIZE  16u
#endif

typedef enum {
    FASTCHG_ISR_EV_NONE = 0,
    FASTCHG_ISR_EV_CC_CHANGE = 1,
    FASTCHG_ISR_EV_PD_TX_DONE = 2,
    FASTCHG_ISR_EV_PD_HARD_RESET = 3,
    FASTCHG_ISR_EV_AWD_FAULT = 4,
    FASTCHG_ISR_EV_UART_RX = 5,
    FASTCHG_ISR_EV_TIM_PULSE_DONE = 6
} fastchg_isr_ev_type_t;

typedef struct {
    uint32_t timestamp_ms;
    uint16_t arg0;
    uint8_t  type;
    uint8_t  arg1;
} fastchg_isr_event_t;

typedef struct {
    fastchg_isr_event_t buf[FASTCHG_ISR_QUEUE_SIZE];
    volatile uint16_t overflow_cnt;
    volatile uint8_t head;
    volatile uint8_t tail;
} fastchg_spsc_queue_t;

#endif
