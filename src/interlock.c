#include <string.h>
#include "fastchg/interlock.h"

void fastchg_interlock_init(fastchg_interlock_t *il) {
    if (!il) {
        return;
    }
    memset(il, 0, sizeof(*il));
}

void fastchg_interlock_set(fastchg_interlock_t *il, uint16_t lock_bits) {
    if (il) {
        il->active_locks |= lock_bits;
    }
}

void fastchg_interlock_clear(fastchg_interlock_t *il, uint16_t lock_bits) {
    if (il) {
        il->active_locks &= (uint16_t)(~lock_bits);
    }
}

bool fastchg_interlock_has(const fastchg_interlock_t *il, uint16_t lock_bits) {
    return il ? ((il->active_locks & lock_bits) != 0u) : false;
}

static fastchg_err_t record_violation(fastchg_interlock_t *il, uint32_t mask) {
    if (il) {
        il->last_violation_mask = mask;
        il->violation_count++;
    }
    return FASTCHG_ERR_INTERLOCK;
}

fastchg_err_t fastchg_interlock_check_dpdm_enter(fastchg_interlock_t *il,
                                                 fastchg_proto_t req_proto,
                                                 fastchg_mux_channel_t mux_ch,
                                                 bool usb_sof) {
    if (!il) {
        return FASTCHG_ERR_INVALID_ARG;
    }
    if ((il->active_locks & FASTCHG_LOCK_FAULT_OVP) != 0u) {
        return record_violation(il, FASTCHG_LOCK_FAULT_OVP);
    }
    if ((il->active_locks & FASTCHG_LOCK_SOURCE) != 0u) {
        return record_violation(il, FASTCHG_LOCK_SOURCE);
    }
    /* Block D+/D- fast-charge when CH442E is routed to USB 2.0 Hub or SOF active */
    if (mux_ch == FASTCHG_MUX_CH1_USB_HUB || usb_sof ||
        (il->active_locks & FASTCHG_LOCK_USB_HUB) != 0u) {
        return record_violation(il, FASTCHG_LOCK_USB_HUB);
    }
    /* Block D+/D- VBUS-modifying protocols while explicit USB-PD contract owns VBUS */
    if ((il->active_locks & FASTCHG_LOCK_PD_ACTIVE) != 0u &&
        req_proto != FASTCHG_PROTO_BC12_SDP &&
        req_proto != FASTCHG_PROTO_BC12_CDP &&
        req_proto != FASTCHG_PROTO_BC12_DCP) {
        return record_violation(il, FASTCHG_LOCK_PD_ACTIVE);
    }
    /* Block concurrent D+/D- protocol collision on shared DAC/COMP/USART3/TIM3 pins */
    if ((il->active_locks & FASTCHG_LOCK_DPDM_BUS) != 0u &&
        il->dpdm_owner_proto != FASTCHG_PROTO_NONE &&
        il->dpdm_owner_proto != req_proto) {
        return record_violation(il, FASTCHG_LOCK_DPDM_BUS);
    }
    return FASTCHG_OK;
}

fastchg_err_t fastchg_interlock_check_mux_to_hub(fastchg_interlock_t *il) {
    if (!il) {
        return FASTCHG_ERR_INVALID_ARG;
    }
    if ((il->active_locks & FASTCHG_LOCK_DPDM_BUS) != 0u) {
        return record_violation(il, FASTCHG_LOCK_DPDM_BUS);
    }
    return FASTCHG_OK;
}

fastchg_err_t fastchg_interlock_check_pd_voltage(fastchg_interlock_t *il,
                                                 uint32_t mv, uint32_t ma,
                                                 const fastchg_cable_info_t *cable) {
    if (!il) {
        return FASTCHG_ERR_INVALID_ARG;
    }
    if ((il->active_locks & FASTCHG_LOCK_FAULT_OVP) != 0u) {
        return record_violation(il, FASTCHG_LOCK_FAULT_OVP);
    }
    /* Block PD boost if D+/D- fast-charge protocol still holds bus */
    if (mv > 5000u && (il->active_locks & FASTCHG_LOCK_DPDM_BUS) != 0u) {
        return record_violation(il, FASTCHG_LOCK_DPDM_BUS);
    }
    /* Enforce E-Marker safety interlock for EPR (>20V) */
    if (mv > 20000u) {
        if (!cable || (cable->flags & FASTCHG_CBL_VERIFIED) == 0u ||
            (cable->flags & FASTCHG_CBL_EPR) == 0u ||
            (cable->max_mv > 0u && mv > cable->max_mv)) {
            return record_violation(il, FASTCHG_LOCK_VBUS_RAMP);
        }
    }
    if (ma > 3000u && (!cable || (cable->flags & FASTCHG_CBL_VERIFIED) == 0u || cable->max_ma < ma)) {
        return FASTCHG_ERR_CABLE_LIMIT;
    }
    return FASTCHG_OK;
}

fastchg_err_t fastchg_interlock_check_role_swap(fastchg_interlock_t *il,
                                                bool to_source,
                                                uint32_t vbus_mv,
                                                bool fet_on) {
    if (!il) {
        return FASTCHG_ERR_INVALID_ARG;
    }
    if ((il->active_locks & FASTCHG_LOCK_FAULT_OVP) != 0u) {
        return record_violation(il, FASTCHG_LOCK_FAULT_OVP);
    }
    if (to_source && fet_on && vbus_mv > 5500u) {
        /* Must discharge/open FET before sourcing to prevent back-feed spark */
        return record_violation(il, FASTCHG_LOCK_VBUS_RAMP);
    }
    return FASTCHG_OK;
}

fastchg_err_t fastchg_interlock_check_mtk_pe(fastchg_interlock_t *il) {
    if (!il) {
        return FASTCHG_ERR_INVALID_ARG;
    }
    if ((il->active_locks & (FASTCHG_LOCK_PD_ACTIVE | FASTCHG_LOCK_DPDM_BUS | FASTCHG_LOCK_FAULT_OVP | FASTCHG_LOCK_SOURCE | FASTCHG_LOCK_VBUS_RAMP)) != 0u) {
        return record_violation(il, il->active_locks);
    }
    return FASTCHG_OK;
}

fastchg_err_t fastchg_interlock_check_source_fet_enable(fastchg_interlock_t *il,
                                                        uint32_t port_vbus_mv,
                                                        bool sink_path_active) {
    if (!il) { return FASTCHG_ERR_INVALID_ARG; }
    if ((il->active_locks & FASTCHG_LOCK_FAULT_OVP) != 0u) {
        return record_violation(il, FASTCHG_LOCK_FAULT_OVP);
    }
    if (sink_path_active) {
        return record_violation(il, FASTCHG_LOCK_SOURCE);
    }
    if (port_vbus_mv > 800u) { /* USB-PD vSafe0V <= 0.8V anti-backfeed gate */
        return record_violation(il, FASTCHG_LOCK_VBUS_RAMP);
    }
    return FASTCHG_OK;
}
