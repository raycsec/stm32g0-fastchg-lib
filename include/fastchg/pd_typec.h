#ifndef FASTCHG_PD_TYPEC_H
#define FASTCHG_PD_TYPEC_H

#include <stdint.h>
#include <stdbool.h>
#include "fastchg/types.h"
#include "fastchg/hal_ops.h"

typedef enum {
    TYPEC_STATE_UNATTACHED_SNK = 0,
    TYPEC_STATE_ATTACH_WAIT_SNK,
    TYPEC_STATE_ATTACHED_SNK,
    TYPEC_STATE_UNATTACHED_SRC,
    TYPEC_STATE_ATTACH_WAIT_SRC,
    TYPEC_STATE_ATTACHED_SRC,
    TYPEC_STATE_TRY_SNK,
    TYPEC_STATE_TRY_SRC
} pd_typec_state_t;

typedef enum {
    TYPEC_PORT_SNK = 0,
    TYPEC_PORT_SRC = 1,
    TYPEC_PORT_DRP = 2
} pd_typec_port_mode_t;

typedef struct {
    const fastchg_ucpd_hal_t *ucpd;
    const fastchg_power_ops_t *pwr;
    const fastchg_time_ops_t *time_ops;

    pd_typec_port_mode_t port_mode;
    pd_typec_state_t state;
    fastchg_cc_pin_t polarity;
    fastchg_rp_level_t rp_detected;
    fastchg_rp_level_t rp_advertised;
    bool attached;
    bool frs_enabled;
    bool frs_triggered;
    bool swap_in_progress;
    bool detach_debouncing;

    uint32_t state_ts_ms;
    uint32_t toggle_ts_ms;
    uint8_t last_cc1;
    uint8_t last_cc2;
} pd_typec_t;

void pd_typec_init(pd_typec_t *tc, const fastchg_ucpd_hal_t *ucpd,
                   const fastchg_power_ops_t *pwr, const fastchg_time_ops_t *time_ops,
                   pd_typec_port_mode_t mode, fastchg_rp_level_t rp_adv);
void pd_typec_tick(pd_typec_t *tc, uint32_t now_ms);
fastchg_err_t pd_typec_set_rp(pd_typec_t *tc, fastchg_rp_level_t rp);
fastchg_err_t pd_typec_trigger_frs(pd_typec_t *tc);
void pd_typec_on_frs_rx(pd_typec_t *tc);
uint32_t pd_typec_rp_to_ma(fastchg_rp_level_t rp);

#endif
