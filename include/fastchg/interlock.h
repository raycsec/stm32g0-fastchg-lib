#ifndef FASTCHG_INTERLOCK_H
#define FASTCHG_INTERLOCK_H

#include <stdint.h>
#include <stdbool.h>
#include "fastchg/types.h"
#include "fastchg/hal_ops.h"

/* Resource / Protocol Domain Locks */
typedef enum {
    FASTCHG_LOCK_NONE      = 0u,
    FASTCHG_LOCK_USB_HUB   = (1u << 0), /* CH442E Ch1 active or USB SOF detected */
    FASTCHG_LOCK_PD_ACTIVE = (1u << 1), /* Explicit USB-PD contract active on CC */
    FASTCHG_LOCK_DPDM_BUS  = (1u << 2), /* A D+/D- protocol owns DAC/COMP/USART3/TIM3 */
    FASTCHG_LOCK_VBUS_RAMP = (1u << 3), /* VBUS transition / role swap in progress */
    FASTCHG_LOCK_FAULT_OVP = (1u << 4), /* Hardware OVP/OCP/OTP fault latched */
    FASTCHG_LOCK_SOURCE    = (1u << 5)  /* Port currently sourcing VBUS */
} fastchg_lock_bit_t;

/* Active-Protocol Overlay Arena Owner IDs (Only handshaked protocol occupies RAM) */
typedef enum {
    FASTCHG_ARENA_NONE = 0,
    FASTCHG_ARENA_QC,
    FASTCHG_ARENA_UFCS,
    FASTCHG_ARENA_MTK_PE,
    FASTCHG_ARENA_XIAOMI,
    FASTCHG_ARENA_VOOC,
    FASTCHG_ARENA_VIVO,
    FASTCHG_ARENA_SCP
} fastchg_arena_owner_t;

typedef struct {
    uint16_t active_locks;
    fastchg_arena_owner_t arena_owner;
    fastchg_proto_t dpdm_owner_proto;
    uint32_t last_violation_mask;
    uint16_t violation_count;
} fastchg_interlock_t;

void fastchg_interlock_init(fastchg_interlock_t *il);
void fastchg_interlock_set(fastchg_interlock_t *il, uint16_t lock_bits);
void fastchg_interlock_clear(fastchg_interlock_t *il, uint16_t lock_bits);
bool fastchg_interlock_has(const fastchg_interlock_t *il, uint16_t lock_bits);

/* Mandatory pre-activation interlock gates */
fastchg_err_t fastchg_interlock_check_dpdm_enter(fastchg_interlock_t *il,
                                                 fastchg_proto_t req_proto,
                                                 fastchg_mux_channel_t mux_ch,
                                                 bool usb_sof);
fastchg_err_t fastchg_interlock_check_mux_to_hub(fastchg_interlock_t *il);
fastchg_err_t fastchg_interlock_check_pd_voltage(fastchg_interlock_t *il,
                                                 uint32_t mv, uint32_t ma,
                                                 const fastchg_cable_info_t *cable);
fastchg_err_t fastchg_interlock_check_role_swap(fastchg_interlock_t *il,
                                                bool to_source,
                                                uint32_t vbus_mv,
                                                bool fet_on);
fastchg_err_t fastchg_interlock_check_mtk_pe(fastchg_interlock_t *il);

fastchg_err_t fastchg_interlock_check_source_fet_enable(fastchg_interlock_t *il, uint32_t port_vbus_mv, bool sink_path_active);

#endif
