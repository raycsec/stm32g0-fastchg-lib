#include <string.h>
#include "fastchg/config.h"
#if FASTCHG_ENABLE_PD
#include "fastchg/pd_typec.h"
#include "fastchg/pd_defs.h"

#define CC_SNK_OPEN    0u
#define CC_SNK_RP_DEF  1u
#define CC_SNK_RP_1P5  2u
#define CC_SNK_RP_3P0  3u

#define CC_SRC_RA      0u
#define CC_SRC_RD      1u
#define CC_SRC_OPEN    2u

#define DRP_TOGGLE_MS  40u

static fastchg_cc_term_t rp_to_term(fastchg_rp_level_t rp) {
    if (rp == FASTCHG_RP_3P0A) { return FASTCHG_CC_TERM_RP_3P0A; }
    if (rp == FASTCHG_RP_1P5A) { return FASTCHG_CC_TERM_RP_1P5A; }
    return FASTCHG_CC_TERM_RP_DEF;
}

uint32_t pd_typec_rp_to_ma(fastchg_rp_level_t rp) {
    switch (rp) {
        case FASTCHG_RP_3P0A:    return 3000u;
        case FASTCHG_RP_1P5A:    return 1500u;
        case FASTCHG_RP_DEFAULT: return 500u;
        default:                 return 0u;
    }
}

void pd_typec_init(pd_typec_t *tc, const fastchg_ucpd_hal_t *ucpd,
                   const fastchg_power_ops_t *pwr, const fastchg_time_ops_t *time_ops,
                   pd_typec_port_mode_t mode, fastchg_rp_level_t rp_adv) {
    if (!tc) { return; }
    memset(tc, 0, sizeof(*tc));
    tc->ucpd = ucpd;
    tc->pwr = pwr;
    tc->time_ops = time_ops;
    tc->port_mode = mode;
    tc->rp_advertised = (rp_adv == FASTCHG_RP_NONE) ? FASTCHG_RP_3P0A : rp_adv;
    tc->state = (mode == TYPEC_PORT_SRC) ? TYPEC_STATE_UNATTACHED_SRC : TYPEC_STATE_UNATTACHED_SNK;
    if (tc->ucpd && tc->ucpd->set_cc_termination) {
        (void)tc->ucpd->set_cc_termination(tc->ucpd->ctx,
            (mode == TYPEC_PORT_SRC) ? rp_to_term(tc->rp_advertised) : FASTCHG_CC_TERM_RD);
    }
}

fastchg_err_t pd_typec_set_rp(pd_typec_t *tc, fastchg_rp_level_t rp) {
    if (!tc || rp == FASTCHG_RP_NONE) { return FASTCHG_ERR_INVALID_ARG; }
    tc->rp_advertised = rp;
    if (tc->state == TYPEC_STATE_UNATTACHED_SRC ||
        tc->state == TYPEC_STATE_ATTACH_WAIT_SRC ||
        tc->state == TYPEC_STATE_ATTACHED_SRC) {
        if (tc->ucpd && tc->ucpd->set_cc_termination) {
            return tc->ucpd->set_cc_termination(tc->ucpd->ctx, rp_to_term(rp));
        }
    }
    return FASTCHG_OK;
}

fastchg_err_t pd_typec_trigger_frs(pd_typec_t *tc) {
    if (!tc || !tc->ucpd || !tc->ucpd->tx_frs_signal) { return FASTCHG_ERR_NOT_READY; }
    tc->frs_triggered = true;
    return tc->ucpd->tx_frs_signal(tc->ucpd->ctx);
}

void pd_typec_on_frs_rx(pd_typec_t *tc) {
    if (!tc) { return; }
    tc->frs_triggered = true;
    if (tc->state == TYPEC_STATE_ATTACHED_SNK) {
        tc->state = TYPEC_STATE_ATTACHED_SRC;
        tc->swap_in_progress = true;
        if (tc->time_ops && tc->time_ops->now_ms) {
            tc->state_ts_ms = tc->time_ops->now_ms(tc->time_ops->ctx);
        }
        if (tc->ucpd && tc->ucpd->set_cc_termination) {
            (void)tc->ucpd->set_cc_termination(tc->ucpd->ctx, rp_to_term(tc->rp_advertised));
        }
    }
}

void pd_typec_tick(pd_typec_t *tc, uint32_t now_ms) {
    uint8_t cc1 = 0u, cc2 = 0u;
    uint32_t vbus_mv = 0u;
    int32_t ibus_ma = 0;
    int16_t temp_c = 250;

    if (!tc || !tc->ucpd || !tc->ucpd->get_cc_state) { return; }
    (void)tc->ucpd->get_cc_state(tc->ucpd->ctx, &cc1, &cc2);
    if (tc->pwr && tc->pwr->read_telemetry) {
        (void)tc->pwr->read_telemetry(tc->pwr->ctx, &vbus_mv, &ibus_ma, &temp_c);
    }

    switch (tc->state) {
        case TYPEC_STATE_UNATTACHED_SNK:
            if (cc1 != CC_SNK_OPEN || cc2 != CC_SNK_OPEN) {
                tc->state = TYPEC_STATE_ATTACH_WAIT_SNK;
                tc->state_ts_ms = now_ms;
                tc->last_cc1 = cc1; tc->last_cc2 = cc2;
            } else if (tc->port_mode == TYPEC_PORT_DRP &&
                       (now_ms - tc->toggle_ts_ms) >= DRP_TOGGLE_MS) {
                tc->state = TYPEC_STATE_UNATTACHED_SRC;
                tc->toggle_ts_ms = now_ms;
                if (tc->ucpd->set_cc_termination) {
                    (void)tc->ucpd->set_cc_termination(tc->ucpd->ctx, rp_to_term(tc->rp_advertised));
                }
            }
            break;

        case TYPEC_STATE_ATTACH_WAIT_SNK:
            if (cc1 == CC_SNK_OPEN && cc2 == CC_SNK_OPEN) {
                tc->state = TYPEC_STATE_UNATTACHED_SNK;
                tc->toggle_ts_ms = now_ms;
            } else if (cc1 != tc->last_cc1 || cc2 != tc->last_cc2) {
                tc->last_cc1 = cc1; tc->last_cc2 = cc2; tc->state_ts_ms = now_ms;
            } else if (vbus_mv >= 3500u && (now_ms - tc->state_ts_ms) >= PD_T_CC_DEBOUNCE_MS) {
                uint8_t active_cc = (cc1 != CC_SNK_OPEN) ? cc1 : cc2;
                tc->polarity = (cc1 != CC_SNK_OPEN) ? FASTCHG_CC1 : FASTCHG_CC2;
                tc->rp_detected = (active_cc == CC_SNK_RP_3P0) ? FASTCHG_RP_3P0A :
                                  (active_cc == CC_SNK_RP_1P5) ? FASTCHG_RP_1P5A :
                                                                 FASTCHG_RP_DEFAULT;
                tc->attached = true;
                tc->state = TYPEC_STATE_ATTACHED_SNK;
                tc->state_ts_ms = now_ms;
                if (tc->ucpd->select_cc_polarity) { (void)tc->ucpd->select_cc_polarity(tc->ucpd->ctx, tc->polarity); }
                if (tc->ucpd->enable_rx) { (void)tc->ucpd->enable_rx(tc->ucpd->ctx, true, true); }
            }
            break;

        case TYPEC_STATE_ATTACHED_SNK: {
            uint8_t active_cc = (tc->polarity == FASTCHG_CC1) ? cc1 : cc2;
            if (!tc->swap_in_progress && active_cc == CC_SNK_OPEN) {
                if (vbus_mv < 3500u) {
                    tc->attached = false;
                    tc->detach_debouncing = false;
                    tc->polarity = FASTCHG_CC_NONE;
                    tc->rp_detected = FASTCHG_RP_NONE;
                    tc->state = TYPEC_STATE_UNATTACHED_SNK;
                    tc->toggle_ts_ms = now_ms;
                    if (tc->ucpd->enable_rx) { (void)tc->ucpd->enable_rx(tc->ucpd->ctx, false, false); }
                } else {
                    tc->detach_debouncing = true;
                    tc->state_ts_ms = now_ms;
                }
            } else {
                tc->detach_debouncing = false;
                if (active_cc != CC_SNK_OPEN) {
                    tc->rp_detected = (active_cc == CC_SNK_RP_3P0) ? FASTCHG_RP_3P0A :
                                      (active_cc == CC_SNK_RP_1P5) ? FASTCHG_RP_1P5A :
                                                                     FASTCHG_RP_DEFAULT;
                }
            }
            break;
        }

        case TYPEC_STATE_UNATTACHED_SRC:
            if (cc1 == CC_SRC_RD || cc2 == CC_SRC_RD) {
                tc->state = TYPEC_STATE_ATTACH_WAIT_SRC;
                tc->state_ts_ms = now_ms;
                tc->last_cc1 = cc1; tc->last_cc2 = cc2;
            } else if (tc->port_mode == TYPEC_PORT_DRP &&
                       (now_ms - tc->toggle_ts_ms) >= DRP_TOGGLE_MS) {
                tc->state = TYPEC_STATE_UNATTACHED_SNK;
                tc->toggle_ts_ms = now_ms;
                if (tc->ucpd->set_cc_termination) {
                    (void)tc->ucpd->set_cc_termination(tc->ucpd->ctx, FASTCHG_CC_TERM_RD);
                }
            }
            break;

        case TYPEC_STATE_ATTACH_WAIT_SRC:
            if (cc1 != CC_SRC_RD && cc2 != CC_SRC_RD) {
                tc->state = TYPEC_STATE_UNATTACHED_SRC;
                tc->toggle_ts_ms = now_ms;
            } else if (cc1 != tc->last_cc1 || cc2 != tc->last_cc2) {
                tc->last_cc1 = cc1; tc->last_cc2 = cc2; tc->state_ts_ms = now_ms;
            } else if ((now_ms - tc->state_ts_ms) >= PD_T_CC_DEBOUNCE_MS) {
                tc->polarity = (cc1 == CC_SRC_RD) ? FASTCHG_CC1 : FASTCHG_CC2;
                tc->attached = true;
                tc->state = TYPEC_STATE_ATTACHED_SRC;
                tc->state_ts_ms = now_ms;
                if (tc->ucpd->select_cc_polarity) { (void)tc->ucpd->select_cc_polarity(tc->ucpd->ctx, tc->polarity); }
                if (tc->ucpd->enable_rx) { (void)tc->ucpd->enable_rx(tc->ucpd->ctx, true, true); }
            }
            break;

        case TYPEC_STATE_ATTACHED_SRC: {
            uint8_t active_cc = (tc->polarity == FASTCHG_CC1) ? cc1 : cc2;
            if (tc->swap_in_progress && (uint32_t)(now_ms - tc->state_ts_ms) >= 480u /* tPSSourceOn max */) {
                tc->swap_in_progress = false;
                tc->state_ts_ms = now_ms;
            }
            if (!tc->swap_in_progress && active_cc != CC_SRC_RD) {
                if (!tc->detach_debouncing) {
                    tc->detach_debouncing = true;
                    tc->state_ts_ms = now_ms;
                } else if ((now_ms - tc->state_ts_ms) >= PD_T_PD_DEBOUNCE_MS) {
                    tc->detach_debouncing = false;
                    tc->attached = false;
                    tc->polarity = FASTCHG_CC_NONE;
                    tc->state = TYPEC_STATE_UNATTACHED_SRC;
                    tc->toggle_ts_ms = now_ms;
                    if (tc->ucpd->enable_rx) { (void)tc->ucpd->enable_rx(tc->ucpd->ctx, false, false); }
                }
            } else {
                tc->detach_debouncing = false;
                if (!tc->swap_in_progress) {
                    tc->state_ts_ms = now_ms;
                }
            }
            break;
        }

        default:
            tc->state = TYPEC_STATE_UNATTACHED_SNK;
            break;
    }
}

#else
typedef int fastchg_pd_typec_disabled_t;
#endif
