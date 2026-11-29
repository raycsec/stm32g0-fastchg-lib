#ifndef FASTCHG_POLICY_ARBITER_H
#define FASTCHG_POLICY_ARBITER_H

#include <stdint.h>
#include <stdbool.h>
#include "fastchg/types.h"
#include "fastchg/hal_ops.h"
#if FASTCHG_ENABLE_PD
#include "fastchg/pd_pe.h"
#endif
#if FASTCHG_ENABLE_DPDM
#include "fastchg/dpdm.h"
#endif

#if FASTCHG_ENABLE_POLICY

typedef struct {
    uint16_t desired_vbus_mv;
    uint16_t desired_ibus_ma;
    uint8_t  chosen_proto;
    uint8_t  flags; /* bit0=dual_slot, bit1=cable_clamped, bit2=thermal_derated */
} fastchg_policy_decision_t;

#define POLICY_DEC_DUAL_SLOT       (1u << 0)
#define POLICY_DEC_CABLE_CLAMPED   (1u << 1)
#define POLICY_DEC_THERMAL_DERATED (1u << 2)

typedef struct {
    uint16_t headroom_mv;
    uint16_t dual_slot_min_mv;
    uint16_t dual_slot_max_mv;
    int16_t  temp_derate_deci_c;
    uint16_t max_system_ma;
} fastchg_policy_cfg_t;

void fastchg_policy_default_cfg(fastchg_policy_cfg_t *cfg);

fastchg_err_t fastchg_policy_compute(const fastchg_policy_cfg_t *cfg,
                                     const fastchg_bms_ops_t *bms,
                                     const fastchg_charger_report_t *report,
                                     int16_t board_temp_deci_c,
                                     fastchg_policy_decision_t *out);

fastchg_err_t fastchg_policy_apply(const fastchg_policy_decision_t *dec,
                                   void *pe_ptr,
                                   void *dpdm_ptr);

#endif
#endif
