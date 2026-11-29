#include <string.h>
#include "fastchg/config.h"
#if FASTCHG_ENABLE_PD
#include "fastchg/pd_pe.h"
#include "fastchg/pd_defs.h"

static uint32_t pe_now(const pd_pe_t *pe) {
    return (pe->time_ops && pe->time_ops->now_ms) ? pe->time_ops->now_ms(pe->time_ops->ctx) : 0u;
}

#if FASTCHG_ENABLE_PD_EMARKER
static void pe_decode_cable_identity(pd_pe_t *pe, const uint32_t *vdos, uint8_t cnt) {
    uint32_t id_hdr, prod_vdo, cab_vdo;
    uint8_t ptype, cur_bits, v_bits;
    if (cnt < 4u) { return; }
    id_hdr = vdos[1]; prod_vdo = vdos[3];
    pe->cable.flags = FASTCHG_CBL_PRESENT | FASTCHG_CBL_VERIFIED;
    pe->cable.vid = (uint16_t)(id_hdr & 0xFFFFu);
    pe->cable.pid = (uint16_t)(prod_vdo >> 16);
    ptype = (uint8_t)((id_hdr >> 27) & 7u);
    if (ptype == 4u) { pe->cable.flags |= FASTCHG_CBL_ACTIVE; }
    if (cnt >= 5u) {
        cab_vdo = vdos[4];
        pe->cable.latency_code = (uint8_t)((cab_vdo >> 13) & 0x0Fu);
        pe->cable.usb_speed = (uint8_t)(cab_vdo & 7u);
        cur_bits = (uint8_t)((cab_vdo >> 5) & 3u);
        pe->cable.max_ma = (cur_bits == 2u) ? 5000u : 3000u;
        v_bits = (uint8_t)((cab_vdo >> 9) & 3u);
        pe->cable.max_mv = (v_bits == 3u) ? 50000u : (v_bits == 2u) ? 40000u : (v_bits == 1u) ? 30000u : 20000u;
        if (pe->cable.max_mv >= 50000u && pe->cable.max_ma >= 5000u) { pe->cable.flags |= FASTCHG_CBL_EPR; }
    } else {
        pe->cable.max_ma = 3000u; pe->cable.max_mv = 20000u;
    }
    if ((pe->cable.flags & FASTCHG_CBL_ACTIVE) != 0u && cnt >= 6u) {
        if (((vdos[5] >> 16) & 1u) != 0u) { pe->cable.flags |= FASTCHG_CBL_RETIMER; }
        else { pe->cable.flags |= FASTCHG_CBL_REDRIVER; }
    }
}

static void pe_handle_cable_msg(pd_pe_t *pe, const pd_prl_msg_t *msg) {
    uint8_t mtype = pd_hdr_type(msg->header), ndo = pd_hdr_ndo(msg->header);
    if (!msg->is_extended && mtype == PD_DATA_VDM && ndo >= 1u) {
        uint32_t vdos[7]; uint8_t i, cmd;
        if (ndo > 7u) { return; }
        for (i = 0; i < ndo; ++i) { vdos[i] = pd_le32_read(&msg->data[(uint16_t)i * 4u]); }
        cmd = (uint8_t)(vdos[0] & 0x1Fu);
        if (((vdos[0] >> 6) & 3u) == PD_VDM_CMDTYPE_ACK) {
            if (cmd == PD_VDM_CMD_DISCOVER_ID) { pe_decode_cable_identity(pe, vdos, ndo); }
            else if (cmd == PD_VDM_CMD_DISCOVER_SVIDS && ndo >= 2u) {
                pe->cable.svid_count = 0u;
                for (i = 1u; i < ndo && pe->cable.svid_count < 2u; ++i) {
                    uint16_t s1 = (uint16_t)(vdos[i] >> 16), s2 = (uint16_t)(vdos[i] & 0xFFFFu);
                    if (s1 != 0u && pe->cable.svid_count < 2u) { pe->cable.svids[pe->cable.svid_count++] = s1; }
                    if (s2 != 0u && pe->cable.svid_count < 2u) { pe->cable.svids[pe->cable.svid_count++] = s2; }
                }
            } else if (cmd == PD_VDM_CMD_DISCOVER_MODES && ndo >= 2u) {
                pe->cable.mode_count = 0u;
                for (i = 1u; i < ndo && pe->cable.mode_count < 2u; ++i) { pe->cable.modes[pe->cable.mode_count++] = vdos[i]; }
            }
        }
    } else if (!msg->is_extended && mtype == PD_DATA_REVISION && msg->data_len >= 4u) {
        pe->cable.revision_rmdo = pd_le32_read(msg->data);
    } else if (msg->is_extended && mtype == PD_EXT_MANUF_INFO && msg->data_len >= 4u) {
        uint16_t slen = (uint16_t)(msg->data_len - 4u);
        if (slen >= sizeof(pe->cable.manufacturer)) { slen = (uint16_t)(sizeof(pe->cable.manufacturer) - 1u); }
        memcpy(pe->cable.manufacturer, &msg->data[4], slen);
        pe->cable.manufacturer[slen] = '\0';
    }
}
#endif

#if FASTCHG_ENABLE_PD_SOURCE
static void pe_send_source_caps(pd_pe_t *pe) {
    uint8_t n;
    if (pe->src_pdo_count == 0u) { return; }
    n = (pe->src_pdo_count > 7u) ? 7u : pe->src_pdo_count;
    (void)pd_prl_send_data(&pe->prl, FASTCHG_SOP, PD_DATA_SRC_CAP, pe->src_pdos, n);
    pe->src_re_adv_count++;
}

static void pe_handle_sink_rdo(pd_pe_t *pe, uint32_t rdo) {
    uint8_t pos = (uint8_t)((rdo >> 28) & 0x0Fu);
    fastchg_pdo_info_t info;
    uint32_t req_mv = 5000u, req_ma = 1000u;
    uint16_t slew;
    if (!pe) { return; }
    slew = (pe->limits && pe->limits->slew_mv_per_ms > 0u) ? pe->limits->slew_mv_per_ms : 15u;

    if (pos == 0u || pos > pe->src_pdo_count || pe->src_pdos[pos - 1u] == 0u) {
        (void)pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_REJECT);
        return;
    }
    pd_decode_pdo(pos, pe->src_pdos[pos - 1u], &info);

    if (info.kind == FASTCHG_PDO_FIXED) {
        req_mv = info.max_mv;
        req_ma = ((rdo >> 10) & 0x3FFu) * 10u;
        if (req_ma > info.max_ma) { (void)pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_REJECT); return; }
    } else if (info.kind == FASTCHG_PDO_SPR_PPS) {
        req_mv = ((rdo >> 9) & 0xFFFu) * 20u;
        req_ma = (rdo & 0x7Fu) * 50u;
        if (req_mv < info.min_mv || req_mv > info.max_mv || req_ma > info.max_ma) {
            (void)pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_REJECT); return;
        }
        pe->flags |= PE_FLAG_PPS;
    } else if (info.kind == FASTCHG_PDO_SPR_AVS || info.kind == FASTCHG_PDO_EPR_AVS) {
        req_mv = ((rdo >> 9) & 0xFFFu) * 25u;
        req_ma = (rdo & 0x7Fu) * 50u;
        if (req_mv < info.min_mv || req_mv > info.max_mv) {
            (void)pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_REJECT); return;
        }
        pe->flags |= PE_FLAG_AVS;
    }

    if (pe->limits) {
        if (req_mv > pe->limits->source_max_mv || req_ma > pe->limits->source_max_ma) {
            (void)pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_REJECT);
            return;
        }
    }

    pe->pps_hb_ts_ms = pe_now(pe);
    if (pe->interlock) { fastchg_interlock_set(pe->interlock, FASTCHG_LOCK_PD_ACTIVE); }
    pe->src_target_mv = (uint16_t)req_mv;
    pe->src_target_ma = (uint16_t)req_ma;
    pe->active_pdo_pos = pos;
    pe->state = PE_SRC_RAMP_VBUS;
    pe->state_ts_ms = pe_now(pe);

    (void)pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_ACCEPT);
    if (pe->pwr && pe->pwr->set_vbus_target) {
        (void)pe->pwr->set_vbus_target(pe->pwr->ctx, req_mv, req_ma, slew);
    }
}
#endif

static void pe_apply_power_role_transition(pd_pe_t *pe, fastchg_power_role_t new_pr, uint32_t now) {
    pd_prl_set_roles(&pe->prl, new_pr, pe->prl.drole, pe->prl.spec_rev);
    pe->flags &= (uint8_t)(~(PE_FLAG_CONTRACT | PE_FLAG_PPS | PE_FLAG_AVS | PE_FLAG_EPR));
    pe->state_ts_ms = now;
    if (new_pr == FASTCHG_ROLE_SOURCE) {
        if (pe->interlock) { fastchg_interlock_set(pe->interlock, FASTCHG_LOCK_SOURCE); }
        if (pe->pwr && pe->pwr->lock_local_power) { (void)pe->pwr->lock_local_power(pe->pwr->ctx, true); }
        if (pe->pwr && pe->pwr->set_vbus_bleed) { (void)pe->pwr->set_vbus_bleed(pe->pwr->ctx, false); }
        if (pe->pwr && pe->pwr->set_vbus_target) { (void)pe->pwr->set_vbus_target(pe->pwr->ctx, 5000u, 3000u, 15u); }
        pe->pps_hb_ts_ms = now; pe->epr_hb_ts_ms = now;
        pe->state = PE_SRC_PREBUILD_5V;
    } else {
        if (pe->pwr && pe->pwr->set_vbus_fet) { (void)pe->pwr->set_vbus_fet(pe->pwr->ctx, false); }
        if (pe->pwr && pe->pwr->lock_local_power) { (void)pe->pwr->lock_local_power(pe->pwr->ctx, false); }
        if (pe->interlock) { fastchg_interlock_clear(pe->interlock, FASTCHG_LOCK_SOURCE); }
        pe->state = PE_SNK_WAIT_CAP;
    }
}

static void pe_on_prl_rx(void *owner, const pd_prl_msg_t *msg) {
    pd_pe_t *pe = (pd_pe_t *)owner;
    uint8_t mtype, ndo;
    uint32_t now;

    if (!pe || !msg) { return; }
    now = pe_now(pe);
    mtype = pd_hdr_type(msg->header);
    ndo = pd_hdr_ndo(msg->header);

#if FASTCHG_ENABLE_PD_EMARKER
    if (msg->sop == FASTCHG_SOP_PRIME || msg->sop == FASTCHG_SOP_DPRIME) {
        pe_handle_cable_msg(pe, msg);
        return;
    }
#endif

    if (pd_ext_handle_rx(&pe->ext, &pe->prl, msg, pe->peer_pdos, &pe->peer_pdo_count)) {
#if FASTCHG_ENABLE_PD_EPR
        if (msg->is_extended && mtype == PD_EXT_EXTENDED_CTRL && msg->data_len >= 2u &&
            (msg->data[0] == PD_ECDB_EPR_KEEPALIVE || msg->data[0] == PD_ECDB_EPR_KEEPALIVE_ACK)) {
            pe->epr_hb_ts_ms = now;
        }
        if (msg->is_extended && mtype == PD_EXT_EPR_SRC_CAP) {
            pe->flags |= PE_FLAG_EPR;
            pe->epr_hb_ts_ms = now;
            pe->state = PE_SNK_READY;
        }
#endif
        return;
    }

    if (!msg->is_extended && ndo == 0u) {
        switch (mtype) {
            case PD_CTRL_ACCEPT:
                if (pe->state == PE_SNK_SELECT_CAP) {
                    pe->state = PE_SNK_TRANSITION;
                    pe->state_ts_ms = now;
                } else if (pe->state == PE_SWAP_IN_PROGRESS) {
                    if (pe->pending_swap_cmd == PD_CTRL_DR_SWAP) {
                        fastchg_data_role_t new_dr = (pe->prl.drole == FASTCHG_DATA_UFP) ? FASTCHG_DATA_DFP : FASTCHG_DATA_UFP;
                        pd_prl_set_roles(&pe->prl, pe->prl.prole, new_dr, pe->prl.spec_rev);
                        pe->state = (pe->prl.prole == FASTCHG_ROLE_SOURCE) ? PE_SRC_READY : PE_SNK_READY;
                    } else if (pe->pending_swap_cmd == PD_CTRL_PR_SWAP || pe->pending_swap_cmd == PD_CTRL_FR_SWAP) {
                        fastchg_power_role_t new_pr = (pe->prl.prole == FASTCHG_ROLE_SINK) ? FASTCHG_ROLE_SOURCE : FASTCHG_ROLE_SINK;
                        pe_apply_power_role_transition(pe, new_pr, now);
                    } else if (pe->pending_swap_cmd == PD_CTRL_VCONN_SWAP) {
                        pe->flags ^= PE_FLAG_VCONN;
                        if (pe->pwr && pe->pwr->set_vconn) {
                            (void)pe->pwr->set_vconn(pe->pwr->ctx, pe->typec.polarity, (pe->flags & PE_FLAG_VCONN) != 0u);
                        }
                        if ((pe->flags & PE_FLAG_VCONN) != 0u) { (void)pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_PS_RDY); }
                        pe->state = (pe->prl.prole == FASTCHG_ROLE_SOURCE) ? PE_SRC_READY : PE_SNK_READY;
                    } else if (pe->pending_swap_cmd == PD_CTRL_DATA_RESET) {
                        (void)pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_DATA_RESET_COMPLETE);
                        pe->state = (pe->prl.prole == FASTCHG_ROLE_SOURCE) ? PE_SRC_READY : PE_SNK_READY;
                    }
                    pe->pending_swap_cmd = 0u;
                }
                break;

            case PD_CTRL_PS_RDY:
                if (pe->state == PE_SNK_TRANSITION || pe->state == PE_SNK_SELECT_CAP) {
                    pe->flags |= PE_FLAG_CONTRACT;
                    pe->contract_mv = pe->req_mv;
                    pe->contract_ma = pe->req_ma;
                    pe->state = PE_SNK_READY;
                    pe->pps_hb_ts_ms = now;
                    pe->epr_hb_ts_ms = now;
                    if (pe->interlock) { fastchg_interlock_set(pe->interlock, FASTCHG_LOCK_PD_ACTIVE); }
                }
                break;

            case PD_CTRL_GOTOMIN:
                if (pe->prl.prole == FASTCHG_ROLE_SINK && pe->pwr && pe->pwr->set_vbus_target) {
                    pe->contract_ma = 500u;
                    (void)pe->pwr->set_vbus_target(pe->pwr->ctx, pe->contract_mv, 500u, 15u);
                }
                break;

            case PD_CTRL_DATA_RESET:
                (void)pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_ACCEPT);
                (void)pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_DATA_RESET_COMPLETE);
                break;

            case PD_CTRL_REJECT:
            case PD_CTRL_WAIT:
                if (pe->state == PE_SNK_SELECT_CAP || pe->state == PE_SWAP_IN_PROGRESS) {
                    pe->state = (pe->prl.prole == FASTCHG_ROLE_SOURCE) ? PE_SRC_READY : PE_SNK_READY;
                    pe->pending_swap_cmd = 0u;
                }
                break;

#if FASTCHG_ENABLE_PD_SOURCE
            case PD_CTRL_GET_SRC_CAP:
                if (pe->prl.prole == FASTCHG_ROLE_SOURCE) { pe_send_source_caps(pe); }
                else { (void)pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_NOT_SUPPORTED); }
                break;
#endif
            case PD_CTRL_GET_SNK_CAP:
                if (pe->snk_pdo_count > 0u) {
                    (void)pd_prl_send_data(&pe->prl, FASTCHG_SOP, PD_DATA_SNK_CAP, pe->snk_pdos, pe->snk_pdo_count);
                }
                break;

            case PD_CTRL_DR_SWAP:
                if (pe->prl.prole == FASTCHG_ROLE_SOURCE && (pe->flags & PE_FLAG_KEEP_UFP) != 0u &&
                    pe->prl.drole == FASTCHG_DATA_UFP) {
                    (void)pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_REJECT);
                } else {
                    fastchg_data_role_t new_dr = (pe->prl.drole == FASTCHG_DATA_UFP) ? FASTCHG_DATA_DFP : FASTCHG_DATA_UFP;
                    (void)pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_ACCEPT);
                    pd_prl_set_roles(&pe->prl, pe->prl.prole, new_dr, pe->prl.spec_rev);
                }
                break;

            case PD_CTRL_PR_SWAP:
            case PD_CTRL_FR_SWAP: {
#if FASTCHG_ENABLE_PD_SINK && FASTCHG_ENABLE_PD_SOURCE && FASTCHG_ENABLE_PD_SWAP
                fastchg_power_role_t new_pr = (pe->prl.prole == FASTCHG_ROLE_SINK) ? FASTCHG_ROLE_SOURCE : FASTCHG_ROLE_SINK;
                (void)pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_ACCEPT);
                pe_apply_power_role_transition(pe, new_pr, now);
#else
                (void)pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_REJECT);
#endif
                break;
            }

            case PD_CTRL_VCONN_SWAP:
                (void)pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_ACCEPT);
                pe->flags ^= PE_FLAG_VCONN;
                if (pe->pwr && pe->pwr->set_vconn) {
                    (void)pe->pwr->set_vconn(pe->pwr->ctx, pe->typec.polarity, (pe->flags & PE_FLAG_VCONN) != 0u);
                }
                break;

            case PD_CTRL_SOFT_RESET:
                (void)pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_ACCEPT);
                pe->state = (pe->prl.prole == FASTCHG_ROLE_SOURCE) ? PE_SRC_SEND_CAP : PE_SNK_WAIT_CAP;
                pe->state_ts_ms = now;
                break;

            default: break;
        }
        return;
    }

    if (!msg->is_extended && ndo > 0u) {
        switch (mtype) {
            case PD_DATA_SRC_CAP: {
                uint8_t i, n = (ndo > 7u) ? 7u : ndo;
                uint8_t rx_rev = pd_hdr_rev(msg->header);
                if (rx_rev < pe->prl.spec_rev) { pd_prl_set_roles(&pe->prl, pe->prl.prole, pe->prl.drole, rx_rev); }
                pe->peer_pdo_count = n;
                for (i = 0; i < n; ++i) {
                    pd_decode_pdo((uint8_t)(i + 1u), pd_le32_read(&msg->data[(uint16_t)i * 4u]), &pe->peer_pdos[i]);
                }
                pe->flags &= (uint8_t)(~PE_FLAG_EPR);
                if ((pe->flags & PE_FLAG_CONTRACT) == 0u) {
                    uint32_t safe_ma = (pe->peer_pdos[0].max_ma < 3000u) ? pe->peer_pdos[0].max_ma : 3000u;
                    (void)pd_pe_request_power(pe, 5000u, safe_ma);
                } else {
                    if (pd_pe_request_power(pe, pe->contract_mv, pe->contract_ma) != FASTCHG_OK) {
                        uint32_t safe_ma = (pe->peer_pdos[0].max_ma < 3000u) ? pe->peer_pdos[0].max_ma : 3000u;
                        (void)pd_pe_request_power(pe, 5000u, safe_ma);
                    }
                }
                break;
            }
            case PD_DATA_ENTER_USB:
                if (msg->data_len >= 4u) {
                    pe->last_enter_usb_eudo = pd_le32_read(msg->data);
                    (void)pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_ACCEPT);
                }
                break;
#if FASTCHG_ENABLE_PD_SOURCE
            case PD_DATA_REQUEST:
                if (pe->prl.prole == FASTCHG_ROLE_SOURCE && msg->data_len >= 4u) { pe_handle_sink_rdo(pe, pd_le32_read(msg->data)); }
                break;
            case PD_DATA_EPR_REQUEST:
                if (pe->prl.prole == FASTCHG_ROLE_SOURCE && msg->data_len >= 8u) { pe_handle_sink_rdo(pe, pd_le32_read(msg->data)); }
                break;
#endif
#if FASTCHG_ENABLE_PD_EPR
            case PD_DATA_EPR_MODE:
                if (msg->data_len >= 4u) {
                    uint8_t action = (uint8_t)(pd_le32_read(msg->data) >> 24);
                    if (pe->prl.prole == FASTCHG_ROLE_SINK) {
                        if (action == PD_EPRM_ACTION_ENTER_OK) {
                            pe->flags |= PE_FLAG_EPR;
                            pe->state = PE_SNK_EPR_WAIT_CAP;
                            pe->state_ts_ms = now;
                            pe->epr_hb_ts_ms = now;
                        } else if (action == PD_EPRM_ACTION_ENTER_FAIL || action == PD_EPRM_ACTION_EXIT) {
                            pe->flags &= (uint8_t)(~PE_FLAG_EPR);
                            pe->state = PE_SNK_READY;
                        }
                    }
#if FASTCHG_ENABLE_PD_SOURCE
                    else if (pe->prl.prole == FASTCHG_ROLE_SOURCE && action == PD_EPRM_ACTION_ENTER) {
                        uint32_t max_mw = (pe->limits && pe->limits->source_max_mw > 0u) ? pe->limits->source_max_mw : 140000u;
                        if (max_mw >= 140000u && (!pe->limits || pe->limits->source_max_mv >= 28000u)) {
                            uint32_t ok = ((uint32_t)PD_EPRM_ACTION_ENTER_OK << 24);
                            pe->flags |= PE_FLAG_EPR;
                            /* Start the 500 ms Source watchdog from the moment EPR is entered,
                               otherwise an EPR request arriving later than 500 ms after attach
                               would immediately trip a false Hard Reset. */
                            pe->epr_hb_ts_ms = now;
                            (void)pd_prl_send_data(&pe->prl, FASTCHG_SOP, PD_DATA_EPR_MODE, &ok, 1u);
                            (void)pd_pe_source_broadcast_epr_caps(pe, max_mw);
                        } else {
                            uint32_t fail = ((uint32_t)PD_EPRM_ACTION_ENTER_FAIL << 24);
                            (void)pd_prl_send_data(&pe->prl, FASTCHG_SOP, PD_DATA_EPR_MODE, &fail, 1u);
                        }
                    }
#endif
                }
                break;
#endif
            case PD_DATA_BIST:
                if (msg->data_len >= 4u && ((pd_le32_read(msg->data) >> 28) == 5u) &&
                    pe->prl.ucpd && pe->prl.ucpd->set_bist_carrier) {
                    (void)pe->prl.ucpd->set_bist_carrier(pe->prl.ucpd->ctx, true);
                }
                break;
            default: break;
        }
    }
}

static void pe_on_prl_event(void *owner, fastchg_err_t status, bool hard_reset) {
    pd_pe_t *pe = (pd_pe_t *)owner;
    if (!pe) { return; }
#if FASTCHG_ENABLE_PD_SOURCE
    if (status == FASTCHG_OK && !hard_reset && pe->prl.prole == FASTCHG_ROLE_SOURCE) {
            if (pe->interlock) { fastchg_interlock_set(pe->interlock, FASTCHG_LOCK_PD_ACTIVE); }
    }
#endif
    if (hard_reset) {
        pe->flags &= (uint8_t)(~(PE_FLAG_CONTRACT | PE_FLAG_EPR | PE_FLAG_PPS | PE_FLAG_AVS));
#if FASTCHG_ENABLE_PD_PPS || FASTCHG_ENABLE_PD_AVS
        pe->dyn_ramp.active = false;
#endif
        if (pe->interlock) { fastchg_interlock_clear(pe->interlock, FASTCHG_LOCK_PD_ACTIVE); }
        pe->contract_mv = 5000u; pe->contract_ma = 500u;
        pe->state = (pe->prl.prole == FASTCHG_ROLE_SOURCE) ? PE_SRC_PREBUILD_5V : PE_SNK_WAIT_CAP;
        pe->state_ts_ms = pe_now(pe);
        if (pe->pwr && pe->pwr->set_vbus_target) { (void)pe->pwr->set_vbus_target(pe->pwr->ctx, 5000u, 500u, 15u); }
        return;
    }
    if (status == FASTCHG_ERR_TIMEOUT && pe->state == PE_SNK_SELECT_CAP) {
        pe->state = PE_SNK_WAIT_CAP;
        pe->state_ts_ms = pe_now(pe);
    }
}

void pd_pe_init(pd_pe_t *pe,
                const fastchg_ucpd_hal_t *ucpd,
                const fastchg_power_ops_t *pwr,
                const fastchg_bms_ops_t *bms,
                const fastchg_cfg_ops_t *cfg,
                const fastchg_time_ops_t *time_ops,
                fastchg_interlock_t *interlock,
                const fastchg_limits_t *limits,
                pd_typec_port_mode_t port_mode) {
    if (!pe) { return; }
    memset(pe, 0, sizeof(*pe));
    pe->pwr = pwr; pe->time_ops = time_ops; pe->interlock = interlock; pe->limits = limits;
    pe->flags = PE_FLAG_KEEP_UFP;
#if FASTCHG_ENABLE_PD_EMARKER
    pe->cable.max_ma = 3000u; pe->cable.max_mv = 20000u;
#endif
    pd_prl_init(&pe->prl, ucpd, time_ops, pe_on_prl_rx, pe_on_prl_event, pe);
    pd_typec_init(&pe->typec, ucpd, pwr, time_ops, port_mode, FASTCHG_RP_3P0A);
    pd_ext_init(&pe->ext, cfg, bms, pwr);
#if FASTCHG_ENABLE_PD_SOURCE
    pe->src_pdos[0] = pd_pdo_fixed(5000u, 3000u, (1u << 29) | (1u << 26) | (1u << 25));
    pe->src_pdos[1] = pd_pdo_fixed(9000u, 3000u, 0u);
    pe->src_pdos[2] = pd_pdo_fixed(12000u, 3000u, 0u);
    pe->src_pdos[3] = pd_pdo_fixed(15000u, 3000u, 0u);
    pe->src_pdos[4] = pd_pdo_fixed(20000u, 3250u, 0u);
    pe->src_pdos[5] = pd_pdo_spr_pps(5000u, 21000u, 3000u, false);
    pe->src_pdos[6] = pd_pdo_spr_avs(3000u, 3000u);
    pe->src_pdo_count = 7u;
#endif
    pe->snk_pdos[0] = pd_pdo_fixed(5000u, 3000u, (1u << 29) | (1u << 26) | (1u << 25));
    pe->snk_pdos[1] = pd_pdo_fixed(9000u, 3000u, 0u);
    pe->snk_pdos[2] = pd_pdo_fixed(20000u, 5000u, 0u);
    pe->snk_pdo_count = 3u;
    pe->state = PE_STATE_DISABLED;
}

void pd_pe_on_attach(pd_pe_t *pe, fastchg_power_role_t role, fastchg_cc_pin_t polarity) {
    uint32_t now;
    if (!pe) { return; }
    now = pe_now(pe);
    pd_prl_reset(&pe->prl);
    pe->flags &= PE_FLAG_KEEP_UFP;
    pe->peer_pdo_count = 0u;
    pe->typec.attached = true;
    pe->typec.polarity = polarity;
#if FASTCHG_ENABLE_PD_PPS || FASTCHG_ENABLE_PD_AVS
    pe->dyn_ramp.active = false;
#endif
#if FASTCHG_ENABLE_PD_EMARKER
    memset(&pe->cable, 0, sizeof(pe->cable));
    pe->cable.max_ma = 3000u; pe->cable.max_mv = 20000u;
#endif
    if (role == FASTCHG_ROLE_SOURCE) {
        pd_prl_set_roles(&pe->prl, FASTCHG_ROLE_SOURCE, FASTCHG_DATA_DFP, PD_SPEC_REV_3_X);
        pe->flags |= PE_FLAG_VCONN;
        pe->pps_hb_ts_ms = now; pe->epr_hb_ts_ms = now;
        if (pe->interlock) { fastchg_interlock_set(pe->interlock, FASTCHG_LOCK_SOURCE); }
        if (pe->pwr && pe->pwr->lock_local_power) { (void)pe->pwr->lock_local_power(pe->pwr->ctx, true); }
        if (pe->pwr && pe->pwr->set_vconn) { (void)pe->pwr->set_vconn(pe->pwr->ctx, polarity, true); }
        pe->state = PE_SRC_PREBUILD_5V;
        pe->state_ts_ms = now;
        if (pe->pwr && pe->pwr->set_vbus_bleed) { (void)pe->pwr->set_vbus_bleed(pe->pwr->ctx, false); }
        if (pe->pwr && pe->pwr->set_vbus_target) { (void)pe->pwr->set_vbus_target(pe->pwr->ctx, 5000u, 3000u, 15u); }
    } else {
        pd_prl_set_roles(&pe->prl, FASTCHG_ROLE_SINK, FASTCHG_DATA_UFP, PD_SPEC_REV_3_X);
        if (pe->interlock) { fastchg_interlock_clear(pe->interlock, FASTCHG_LOCK_SOURCE); }
        pe->state = PE_SNK_WAIT_CAP;
        pe->state_ts_ms = now;
    }
}

void pd_pe_on_detach(pd_pe_t *pe) {
    uint32_t now;
    if (!pe) { return; }
    now = pe_now(pe);
    (void)now;
    pd_prl_reset(&pe->prl);
    pe->flags &= PE_FLAG_KEEP_UFP;
    pe->typec.attached = false;
#if FASTCHG_ENABLE_PD_PPS || FASTCHG_ENABLE_PD_AVS
    pe->dyn_ramp.active = false;
#endif
    if (pe->interlock) { fastchg_interlock_clear(pe->interlock, FASTCHG_LOCK_PD_ACTIVE | FASTCHG_LOCK_SOURCE); }
    if (pe->pwr) {
        if (pe->pwr->set_vconn) { (void)pe->pwr->set_vconn(pe->pwr->ctx, pe->typec.polarity, false); }
#if FASTCHG_ENABLE_PD_SOURCE
        if (pe->prl.prole == FASTCHG_ROLE_SOURCE) {
            if (pe->pwr->set_vbus_fet) { (void)pe->pwr->set_vbus_fet(pe->pwr->ctx, false); }
            if (pe->pwr->set_vbus_bleed) { (void)pe->pwr->set_vbus_bleed(pe->pwr->ctx, true); }
            pe->bleed_start_ms = now;
            pe->flags &= (uint8_t)(~PE_FLAG_BLEED_OK);
            pe->state = PE_SRC_BLEED_SAFE0V;
            pe->state_ts_ms = now;
            return;
        }
#endif
    }
    pe->state = PE_STATE_DISABLED;
}

fastchg_err_t pd_pe_sink_set_pdos(pd_pe_t *pe, const uint32_t *pdos, uint8_t count) {
    if (!pe || !pdos || count == 0u || count > 4u) { return FASTCHG_ERR_INVALID_ARG; }
    memcpy(pe->snk_pdos, pdos, (size_t)count * sizeof(uint32_t));
    pe->snk_pdo_count = count;
    return FASTCHG_OK;
}

fastchg_err_t pd_pe_request_power(pd_pe_t *pe, uint32_t mv, uint32_t ma) {
    uint8_t i;
    int8_t best_idx = -1;
    uint32_t capped_mv = mv, capped_ma = ma, rdo = 0u;
    fastchg_pdo_info_t *p;

    if (!pe || pe->peer_pdo_count == 0u) { return FASTCHG_ERR_NOT_READY; }

    /* Global user-configured voltage/current/power safety limits */
    if (pe->limits) { fastchg_clamp_sink_vi(pe->limits, &capped_mv, &capped_ma); }

    if (pe->interlock) {
        if (fastchg_interlock_has(pe->interlock, FASTCHG_LOCK_FAULT_OVP)) { return FASTCHG_ERR_INTERLOCK; }
        if (capped_mv > 5000u && fastchg_interlock_has(pe->interlock, FASTCHG_LOCK_DPDM_BUS)) {
            pe->interlock->last_violation_mask = FASTCHG_LOCK_DPDM_BUS;
            pe->interlock->violation_count++;
            return FASTCHG_ERR_INTERLOCK;
        }
    }

#if FASTCHG_ENABLE_PD_EMARKER
    if ((pe->cable.flags & FASTCHG_CBL_VERIFIED) == 0u) {
        if (capped_ma > 3000u) { capped_ma = 3000u; }
        if (capped_mv > 20000u) { capped_mv = 20000u; }
    } else {
        if (capped_ma > pe->cable.max_ma) { capped_ma = pe->cable.max_ma; }
        if (capped_mv > pe->cable.max_mv) { capped_mv = pe->cable.max_mv; }
    }
#else
    if (capped_ma > 3000u) { capped_ma = 3000u; }
    if (capped_mv > 20000u) { capped_mv = 20000u; }
#endif

    for (i = 0; i < pe->peer_pdo_count; ++i) {
        p = &pe->peer_pdos[i];
        if (p->raw != 0u && p->kind == FASTCHG_PDO_FIXED && p->max_mv == capped_mv && p->max_ma >= capped_ma) {
            best_idx = (int8_t)i; break;
        }
    }
    if (best_idx < 0) {
        for (i = 0; i < pe->peer_pdo_count; ++i) {
            p = &pe->peer_pdos[i];
            if (p->raw == 0u) { continue; }
            if ((p->kind == FASTCHG_PDO_SPR_PPS || p->kind == FASTCHG_PDO_SPR_AVS || p->kind == FASTCHG_PDO_EPR_AVS) &&
                capped_mv >= p->min_mv && capped_mv <= p->max_mv) {
                uint32_t avail_ma = (p->kind == FASTCHG_PDO_SPR_AVS && capped_mv > 15000u) ? p->max_ma_hi : p->max_ma;
                if (avail_ma > 0u) {
                    if (capped_ma > avail_ma) { capped_ma = avail_ma; }
                    best_idx = (int8_t)i; break;
                }
            }
        }
    }
    if (best_idx < 0) {
        for (i = 0; i < pe->peer_pdo_count; ++i) {
            p = &pe->peer_pdos[i];
            if (p->raw != 0u && p->kind == FASTCHG_PDO_FIXED && p->max_mv <= capped_mv) { best_idx = (int8_t)i; }
        }
    }
    if (best_idx < 0) { return FASTCHG_ERR_NO_SUPPORT; }

    p = &pe->peer_pdos[best_idx];
    if (capped_ma > p->max_ma && p->kind != FASTCHG_PDO_SPR_AVS) { capped_ma = p->max_ma; }

    pe->flags &= (uint8_t)(~(PE_FLAG_PPS | PE_FLAG_AVS));
    if (p->kind == FASTCHG_PDO_FIXED) {
        rdo = pd_rdo_fixed(p->pos, capped_ma, capped_ma, (pe->flags & PE_FLAG_EPR) != 0u);
        capped_mv = p->max_mv;
    } else if (p->kind == FASTCHG_PDO_SPR_PPS) {
        rdo = pd_rdo_pps(p->pos, capped_mv, capped_ma, (pe->flags & PE_FLAG_EPR) != 0u);
        pe->flags |= PE_FLAG_PPS;
    } else {
        rdo = pd_rdo_avs(p->pos, capped_mv, capped_ma, (pe->flags & PE_FLAG_EPR) != 0u);
        pe->flags |= PE_FLAG_AVS;
    }

    pe->active_pdo_pos = p->pos;
    pe->req_mv = (uint16_t)capped_mv;
    pe->req_ma = (uint16_t)capped_ma;
    pe->last_rdo = rdo;
    pe->last_rdo_pdo = p->raw;
    pe->state = PE_SNK_SELECT_CAP;
    pe->state_ts_ms = pe_now(pe);

#if FASTCHG_ENABLE_PD_EPR
    if ((pe->flags & PE_FLAG_EPR) != 0u) {
        uint32_t objs[2] = { rdo, p->raw };
        return pd_prl_send_data(&pe->prl, FASTCHG_SOP, PD_DATA_EPR_REQUEST, objs, 2u);
    }
#endif
    return pd_prl_send_data(&pe->prl, FASTCHG_SOP, PD_DATA_REQUEST, &rdo, 1u);
}

#if FASTCHG_ENABLE_PD_PPS || FASTCHG_ENABLE_PD_AVS
fastchg_err_t pd_pe_dynamic_adjust(pd_pe_t *pe, uint32_t target_mv, uint32_t target_ma,
                                   uint16_t step_mv, uint16_t interval_ms) {
    if (!pe || (pe->flags & PE_FLAG_CONTRACT) == 0u) { return FASTCHG_ERR_NOT_READY; }
    if (pe->limits) { fastchg_clamp_sink_vi(pe->limits, &target_mv, &target_ma); }
    if (step_mv == 0u || interval_ms == 0u) {
        pe->dyn_ramp.active = false;
        return pd_pe_request_power(pe, target_mv, target_ma);
    }
    pe->dyn_ramp.active = true;
    pe->dyn_ramp.target_mv = (uint16_t)target_mv;
    pe->dyn_ramp.target_ma = (uint16_t)target_ma;
    pe->dyn_ramp.step_mv = step_mv;
    pe->dyn_ramp.interval_ms = interval_ms;
    pe->dyn_ramp.last_step_ms = pe_now(pe);
    return FASTCHG_OK;
}
#endif

#if FASTCHG_ENABLE_PD_EPR
fastchg_err_t pd_pe_enter_epr(pd_pe_t *pe) {
    uint32_t eprmdo;
    if (!pe || pe->peer_pdo_count == 0u) { return FASTCHG_ERR_NOT_READY; }
    if ((pe->peer_pdos[0].flags & FASTCHG_PDO_FLAG_EPR) == 0u) { return FASTCHG_ERR_NO_SUPPORT; }
#if FASTCHG_ENABLE_PD_EMARKER
    if ((pe->cable.flags & (FASTCHG_CBL_VERIFIED | FASTCHG_CBL_EPR)) != (FASTCHG_CBL_VERIFIED | FASTCHG_CBL_EPR)) {
        return FASTCHG_ERR_CABLE_LIMIT;
    }
#else
    return FASTCHG_ERR_CABLE_LIMIT;
#endif
    eprmdo = ((uint32_t)PD_EPRM_ACTION_ENTER << 24) | ((uint32_t)140u << 16);
    pe->state = PE_SNK_EPR_ENTER;
    pe->state_ts_ms = pe_now(pe);
    return pd_prl_send_data(&pe->prl, FASTCHG_SOP, PD_DATA_EPR_MODE, &eprmdo, 1u);
}

fastchg_err_t pd_pe_exit_epr(pd_pe_t *pe) {
    uint32_t eprmdo = ((uint32_t)PD_EPRM_ACTION_EXIT << 24);
    if (!pe || (pe->flags & PE_FLAG_EPR) == 0u) { return FASTCHG_OK; }
    pe->flags &= (uint8_t)(~PE_FLAG_EPR);
    return pd_prl_send_data(&pe->prl, FASTCHG_SOP, PD_DATA_EPR_MODE, &eprmdo, 1u);
}
#endif

fastchg_err_t pd_pe_request_dr_swap(pd_pe_t *pe) {
    if (!pe) { return FASTCHG_ERR_INVALID_ARG; }
    pe->pending_swap_cmd = PD_CTRL_DR_SWAP; pe->state = PE_SWAP_IN_PROGRESS; pe->state_ts_ms = pe_now(pe);
    return pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_DR_SWAP);
}
fastchg_err_t pd_pe_request_pr_swap(pd_pe_t *pe) {
    if (!pe) { return FASTCHG_ERR_INVALID_ARG; }
    pe->pending_swap_cmd = PD_CTRL_PR_SWAP; pe->state = PE_SWAP_IN_PROGRESS; pe->state_ts_ms = pe_now(pe);
    return pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_PR_SWAP);
}
fastchg_err_t pd_pe_request_vconn_swap(pd_pe_t *pe) {
    if (!pe) { return FASTCHG_ERR_INVALID_ARG; }
    pe->pending_swap_cmd = PD_CTRL_VCONN_SWAP; pe->state = PE_SWAP_IN_PROGRESS; pe->state_ts_ms = pe_now(pe);
    return pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_VCONN_SWAP);
}
fastchg_err_t pd_pe_trigger_frs(pd_pe_t *pe) {
    fastchg_err_t err;
    if (!pe) { return FASTCHG_ERR_INVALID_ARG; }
    err = pd_typec_trigger_frs(&pe->typec);
    if (err != FASTCHG_OK) { return err; }
    pe->pending_swap_cmd = PD_CTRL_FR_SWAP; pe->state = PE_SWAP_IN_PROGRESS; pe->state_ts_ms = pe_now(pe);
    return pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_FR_SWAP);
}
fastchg_err_t pd_pe_send_soft_reset(pd_pe_t *pe) {
    if (!pe) { return FASTCHG_ERR_INVALID_ARG; }
    return pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_SOFT_RESET);
}
fastchg_err_t pd_pe_send_data_reset(pd_pe_t *pe) {
    if (!pe) { return FASTCHG_ERR_INVALID_ARG; }
    pe->pending_swap_cmd = PD_CTRL_DATA_RESET; pe->state = PE_SWAP_IN_PROGRESS; pe->state_ts_ms = pe_now(pe);
    return pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_DATA_RESET);
}
fastchg_err_t pd_pe_send_enter_usb(pd_pe_t *pe, uint32_t eudo) {
    if (!pe) { return FASTCHG_ERR_INVALID_ARG; }
    pe->last_enter_usb_eudo = eudo;
    return pd_prl_send_data(&pe->prl, FASTCHG_SOP, PD_DATA_ENTER_USB, &eudo, 1u);
}
fastchg_err_t pd_pe_send_gotomin(pd_pe_t *pe) {
    if (!pe) { return FASTCHG_ERR_INVALID_ARG; }
    return pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_GOTOMIN);
}

#if FASTCHG_ENABLE_PD_EMARKER
fastchg_err_t pd_pe_probe_emarker(pd_pe_t *pe, fastchg_sop_t sop) {
    uint32_t vhdr;
    if (!pe || (sop != FASTCHG_SOP_PRIME && sop != FASTCHG_SOP_DPRIME)) { return FASTCHG_ERR_INVALID_ARG; }
    vhdr = pd_svdm_hdr(PD_SID_USB_PD, 2u, 0u, PD_VDM_CMDTYPE_REQ, PD_VDM_CMD_DISCOVER_ID);
    return pd_prl_send_data(&pe->prl, sop, PD_DATA_VDM, &vhdr, 1u);
}
#endif

#if FASTCHG_ENABLE_PD_EXT_MSGS
fastchg_err_t pd_pe_interrogate_peer(pd_pe_t *pe) {
    if (!pe) { return FASTCHG_ERR_INVALID_ARG; }
    pe->flags |= PE_FLAG_AUTO_INTERR;
    pe->interrogate_step = 1u;
    return pd_ext_req_revision(&pe->prl, FASTCHG_SOP);
}
#endif

#if FASTCHG_ENABLE_PD_SOURCE
fastchg_err_t pd_pe_source_set_pdos(pd_pe_t *pe, const uint32_t *pdos, uint8_t count) {
    if (!pe || !pdos || count == 0u || count > FASTCHG_MAX_PDOS) { return FASTCHG_ERR_INVALID_ARG; }
    memcpy(pe->src_pdos, pdos, (size_t)count * sizeof(uint32_t));
    pe->src_pdo_count = count;
    if (pe->prl.prole == FASTCHG_ROLE_SOURCE && pe->state == PE_SRC_READY) { pe_send_source_caps(pe); }
    return FASTCHG_OK;
}

fastchg_err_t pd_pe_source_set_power_budget(pd_pe_t *pe, uint32_t max_mw, uint8_t active_slots_mask) {
    uint32_t pdos[7];
    uint8_t cnt = 0u, changed_slots;
    uint32_t cbl_max_ma = 3000u;
    bool cbl_epr = false;
    fastchg_err_t err;
    if (!pe || max_mw < 5000u) { return FASTCHG_ERR_INVALID_ARG; }
#if FASTCHG_ENABLE_PD_EMARKER
    if ((pe->cable.flags & FASTCHG_CBL_VERIFIED) != 0u) {
        cbl_max_ma = (pe->cable.max_ma > 3000u) ? pe->cable.max_ma : 3000u;
        cbl_epr = ((pe->cable.flags & FASTCHG_CBL_EPR) != 0u);
    }
#endif
    if (pe->limits && pe->limits->source_max_mw > 0u && max_mw > pe->limits->source_max_mw) {
        max_mw = pe->limits->source_max_mw;
    }
    if (pe->limits && pe->limits->source_max_ma > 0u && cbl_max_ma > pe->limits->source_max_ma) {
        cbl_max_ma = pe->limits->source_max_ma;
    }

#if FASTCHG_ENABLE_PD_EPR
    if ((pe->flags & PE_FLAG_EPR) != 0u && (max_mw <= 100000u || !cbl_epr)) {
        uint32_t exit_mdo = ((uint32_t)PD_EPRM_ACTION_EXIT << 24);
        pe->flags &= (uint8_t)(~PE_FLAG_EPR);
        (void)pd_prl_send_data(&pe->prl, FASTCHG_SOP, PD_DATA_EPR_MODE, &exit_mdo, 1u);
    }
#endif

    {
        uint32_t epr_bit = (max_mw >= 140000u && cbl_epr) ? (1u << 23) : 0u;
        uint32_t ma20 = (max_mw / 20u);
        if (ma20 > cbl_max_ma) { ma20 = cbl_max_ma; }
        pdos[cnt++] = pd_pdo_fixed(5000u, 3000u, epr_bit | (1u << 29) | (1u << 26));
        if (max_mw >= 27000u) { pdos[cnt++] = pd_pdo_fixed(9000u, 3000u, 0u); }
        if (max_mw >= 36000u) { pdos[cnt++] = pd_pdo_fixed(12000u, 3000u, 0u); }
        if (max_mw >= 45000u) { pdos[cnt++] = pd_pdo_fixed(15000u, 3000u, 0u); }
        if (max_mw >= 50000u && cnt < 7u) { pdos[cnt++] = pd_pdo_fixed(20000u, ma20, 0u); }
#if FASTCHG_ENABLE_PD_PPS
        if (max_mw >= 50000u && cnt < 7u) { pdos[cnt++] = pd_pdo_spr_pps(5000u, 21000u, ma20, false); }
#endif
#if FASTCHG_ENABLE_PD_AVS
        if (max_mw >= 50000u && cnt < 7u) { pdos[cnt++] = pd_pdo_spr_avs(3000u, ma20); }
#endif
    }
    pe->ext.active_source_pdp_w = (uint8_t)((max_mw / 1000u > 240u) ? 240u : (max_mw / 1000u));
#if FASTCHG_ENABLE_PD_EPR
    if (max_mw >= 140000u && cbl_epr && (pe->flags & PE_FLAG_EPR) != 0u) {
        err = pd_pe_source_broadcast_epr_caps(pe, max_mw);
    } else
#endif
    {
        err = pd_pe_source_set_pdos(pe, pdos, cnt);
    }

    changed_slots = (uint8_t)(pe->active_slots_mask ^ active_slots_mask);
    pe->active_slots_mask = active_slots_mask;
#if FASTCHG_ENABLE_PD_EXT_BATTERY
    if (changed_slots != 0u && pe->typec.attached && pe->prl.prole == FASTCHG_ROLE_SOURCE && !pe->prl.tx_in_flight) {
        (void)pd_ext_send_alert(&pe->ext, &pe->prl, (1u << 25), 0u, (uint8_t)(changed_slots & 0x0Fu));
    }
#else
    (void)changed_slots;
#endif
    return err;
}

fastchg_err_t pd_pe_source_update_power_budget(pd_pe_t *pe, uint32_t budget_mw,
                                               bool allow_pps, bool allow_spr_avs) {
    uint32_t pdos[7];
    uint8_t cnt = 0u;
    uint32_t budget_w, max_mv, max_ma;
    if (!pe || budget_mw < 5000u) { return FASTCHG_ERR_INVALID_ARG; }
    if (pe->limits && pe->limits->source_max_mw > 0u && budget_mw > pe->limits->source_max_mw) {
        budget_mw = pe->limits->source_max_mw;
    }
    max_mv = (pe->limits && pe->limits->source_max_mv > 0u) ? pe->limits->source_max_mv : 20000u;
    max_ma = (pe->limits && pe->limits->source_max_ma > 0u) ? pe->limits->source_max_ma : 5000u;
    budget_w = budget_mw / 1000u;

    {
        uint32_t ma5 = (budget_mw / 5u > 3000u) ? 3000u : (budget_mw / 5u);
        if (ma5 > max_ma) { ma5 = max_ma; }
        pdos[cnt++] = pd_pdo_fixed(5000u, ma5, (1u << 29) | (1u << 26) | (1u << 25));
    }
    if (budget_w >= 18u && max_mv >= 9000u) {
        uint32_t ma9 = (budget_mw / 9u > 3000u) ? 3000u : (budget_mw / 9u);
        if (ma9 > max_ma) { ma9 = max_ma; }
        pdos[cnt++] = pd_pdo_fixed(9000u, ma9, 0u);
    }
    if (budget_w >= 27u && max_mv >= 15000u) {
        uint32_t ma15 = (budget_mw / 15u > 3000u) ? 3000u : (budget_mw / 15u);
        if (ma15 > max_ma) { ma15 = max_ma; }
        pdos[cnt++] = pd_pdo_fixed(15000u, ma15, 0u);
    }
    if (budget_w >= 45u && max_mv >= 20000u) {
        uint32_t ma20 = (budget_mw / 20u > max_ma) ? max_ma : (budget_mw / 20u);
        pdos[cnt++] = pd_pdo_fixed(20000u, ma20, 0u);
    }
    if (allow_pps && budget_w >= 25u && cnt < 7u) {
        uint32_t pps_v = (budget_w >= 45u && max_mv >= 20000u) ? 21000u : 11000u;
        uint32_t ma_pps = (budget_mw / (pps_v / 1000u) > 3000u) ? 3000u : (budget_mw / (pps_v / 1000u));
        if (ma_pps > max_ma) { ma_pps = max_ma; }
        pdos[cnt++] = pd_pdo_spr_pps(5000u, pps_v, ma_pps, false);
    }
    if (allow_spr_avs && budget_w >= 27u && max_mv >= 15000u && cnt < 7u) {
        uint32_t ma_lo = (budget_mw / 15u > 3000u) ? 3000u : (budget_mw / 15u);
        uint32_t ma_hi = (budget_w >= 45u && max_mv >= 20000u) ? ((budget_mw / 20u > 3000u) ? 3000u : (budget_mw / 20u)) : 0u;
        pdos[cnt++] = pd_pdo_spr_avs(ma_lo, ma_hi);
    }

    pe->ext.active_source_pdp_w = (uint8_t)((budget_w > 240u) ? 240u : budget_w);
    pe->ext.local_shared_capacity = true;
    return pd_pe_source_set_pdos(pe, pdos, cnt);
}

#if FASTCHG_ENABLE_PD_EPR
fastchg_err_t pd_pe_source_broadcast_epr_caps(pd_pe_t *pe, uint32_t budget_mw) {
    uint8_t buf[FASTCHG_MAX_PDOS * 4u];
    uint8_t i;
    uint32_t budget_w = budget_mw / 1000u;
    uint32_t max_mv;
    if (!pe || budget_w < 100u) { return FASTCHG_ERR_INVALID_ARG; }
    max_mv = (pe->limits && pe->limits->source_max_mv > 0u) ? pe->limits->source_max_mv : 48000u;
    memset(pe->src_pdos, 0, sizeof(pe->src_pdos));
    pe->src_pdos[0] = pd_pdo_fixed(5000u, 3000u, (1u << 23) | (1u << 29));
    pe->src_pdos[1] = pd_pdo_fixed(9000u, 3000u, 0u);
    pe->src_pdos[2] = pd_pdo_fixed(15000u, 3000u, 0u);
    pe->src_pdos[3] = pd_pdo_fixed(20000u, 5000u, 0u);
    if (max_mv >= 28000u) { pe->src_pdos[7] = pd_pdo_fixed(28000u, 5000u, 0u); }
    if (budget_w >= 180u && max_mv >= 36000u) { pe->src_pdos[8] = pd_pdo_fixed(36000u, 5000u, 0u); }
    if (budget_w >= 240u && max_mv >= 48000u) { pe->src_pdos[9] = pd_pdo_fixed(48000u, 5000u, 0u); }
    pe->src_pdos[10] = pd_pdo_epr_avs(15000u, (max_mv > 48000u) ? 48000u : max_mv,
                                      (uint8_t)((budget_w > 240u) ? 240u : budget_w));
    pe->src_pdo_count = 11u;
    for (i = 0; i < 11u; ++i) { pd_le32_write(&buf[i * 4u], pe->src_pdos[i]); }
    pe->src_re_adv_count++;
    return pd_prl_send_ext(&pe->prl, FASTCHG_SOP, PD_EXT_EPR_SRC_CAP, buf, 44u);
}
#endif
#endif

fastchg_proto_t pd_pe_active_proto(const pd_pe_t *pe) {
    if (!pe) { return FASTCHG_PROTO_NONE; }
    if ((pe->flags & PE_FLAG_CONTRACT) == 0u) {
        if (pe->typec.attached) {
            if (pe->typec.rp_detected == FASTCHG_RP_3P0A) { return FASTCHG_PROTO_TYPEC_3P0A; }
            if (pe->typec.rp_detected == FASTCHG_RP_1P5A) { return FASTCHG_PROTO_TYPEC_1P5A; }
            return FASTCHG_PROTO_TYPEC_DEFAULT;
        }
        return FASTCHG_PROTO_NONE;
    }
    if ((pe->flags & PE_FLAG_EPR) != 0u) {
        if ((pe->flags & PE_FLAG_AVS) != 0u && pe->ext.peer_info.pd_rev_minor >= 3u) { return FASTCHG_PROTO_PD_3_3_AVS; }
        return FASTCHG_PROTO_PD_3_1_EPR;
    }
    if ((pe->flags & PE_FLAG_AVS) != 0u) {
        return (pe->ext.peer_info.pd_rev_minor >= 3u) ? FASTCHG_PROTO_PD_3_3_AVS : FASTCHG_PROTO_PD_3_2_AVS;
    }
    if ((pe->flags & PE_FLAG_PPS) != 0u) {
#if FASTCHG_ENABLE_PD_EMARKER
        if (pe->contract_mv >= 8000u && pe->contract_mv <= 11000u && pe->contract_ma >= 4500u &&
            (pe->cable.flags & FASTCHG_CBL_VERIFIED) != 0u && pe->cable.max_ma >= 5000u) {
            return FASTCHG_PROTO_SAMSUNG_SFC2;
        }
#endif
        if (pe->contract_mv >= 15000u && pe->contract_ma >= 4500u) { return FASTCHG_PROTO_QC5_5PLUS; }
        return FASTCHG_PROTO_PPS;
    }
    return (pe->prl.spec_rev >= PD_SPEC_REV_3_X) ? FASTCHG_PROTO_PD_3_0 : FASTCHG_PROTO_PD_2_0;
}

void pd_pe_tick(pd_pe_t *pe, uint32_t now_ms) {
    bool was_attached;
    uint32_t vbus_mv = 5000u;
    int32_t ibus_ma = 0;
    int16_t temp_c = 250;

    if (!pe) { return; }

    was_attached = pe->typec.attached;
    pd_typec_tick(&pe->typec, now_ms);
    if (!was_attached && pe->typec.attached) {
        pd_pe_on_attach(pe, (pe->typec.state == TYPEC_STATE_ATTACHED_SRC) ? FASTCHG_ROLE_SOURCE : FASTCHG_ROLE_SINK,
                        pe->typec.polarity);
    } else if (was_attached && !pe->typec.attached) {
        pd_pe_on_detach(pe);
    }

    pd_prl_tick(&pe->prl, now_ms);
    if (pe->pwr && pe->pwr->read_telemetry) { (void)pe->pwr->read_telemetry(pe->pwr->ctx, &vbus_mv, &ibus_ma, &temp_c); }

    switch (pe->state) {
        case PE_SNK_READY:
#if FASTCHG_ENABLE_PD_PPS || FASTCHG_ENABLE_PD_AVS
            if (pe->dyn_ramp.active && !pe->prl.tx_in_flight &&
                (now_ms - pe->dyn_ramp.last_step_ms) >= pe->dyn_ramp.interval_ms) {
                uint32_t cur = pe->contract_mv, tgt = pe->dyn_ramp.target_mv, next_mv;
                if (cur == tgt && pe->contract_ma == pe->dyn_ramp.target_ma) {
                    pe->dyn_ramp.active = false;
                } else {
                    if (cur < tgt) { next_mv = (tgt - cur > pe->dyn_ramp.step_mv) ? (cur + pe->dyn_ramp.step_mv) : tgt; }
                    else if (cur > tgt) { next_mv = (cur - tgt > pe->dyn_ramp.step_mv) ? (cur - pe->dyn_ramp.step_mv) : tgt; }
                    else { next_mv = tgt; }
                    pe->dyn_ramp.last_step_ms = now_ms;
                    (void)pd_pe_request_power(pe, next_mv, pe->dyn_ramp.target_ma);
                    if (next_mv == tgt) { pe->dyn_ramp.active = false; }
                }
            }
#endif
#if FASTCHG_ENABLE_PD_PPS
            if ((pe->flags & PE_FLAG_PPS) != 0u && !pe->prl.tx_in_flight &&
                (now_ms - pe->pps_hb_ts_ms) >= PD_T_PPS_REQUEST_MS) {
                pe->pps_hb_ts_ms = now_ms;
                (void)pd_prl_send_data(&pe->prl, FASTCHG_SOP, PD_DATA_REQUEST, &pe->last_rdo, 1u);
            }
#endif
#if FASTCHG_ENABLE_PD_EPR
            if ((pe->flags & PE_FLAG_EPR) != 0u && !pe->prl.tx_in_flight &&
                (now_ms - pe->epr_hb_ts_ms) >= PD_T_EPR_KEEPALIVE_MS) {
                uint8_t ka[2] = { PD_ECDB_EPR_KEEPALIVE, 0u };
                pe->epr_hb_ts_ms = now_ms;
                (void)pd_prl_send_ext(&pe->prl, FASTCHG_SOP, PD_EXT_EXTENDED_CTRL, ka, 2u);
            }
#endif
#if FASTCHG_ENABLE_PD_EXT_MSGS
            if ((pe->flags & PE_FLAG_AUTO_INTERR) != 0u && !pe->prl.tx_in_flight && pe->prl.chunk_state == PRL_CHUNK_IDLE) {
                pe->interrogate_step++;
                if (pe->interrogate_step == 2u) { (void)pd_ext_req_scedb(&pe->prl); }
                else if (pe->interrogate_step == 3u) { (void)pd_ext_req_source_info(&pe->prl); }
                else if (pe->interrogate_step == 4u) { (void)pd_ext_req_status(&pe->prl); }
                else if (pe->interrogate_step == 5u) { (void)pd_ext_req_manuf_info(&pe->prl, FASTCHG_SOP, 0u, 0u); }
                else if (pe->interrogate_step == 6u) { (void)pd_ext_req_country_codes(&pe->prl); }
                else { pe->flags &= (uint8_t)(~PE_FLAG_AUTO_INTERR); }
            }
#endif
            break;
#if FASTCHG_ENABLE_PD_SOURCE
        case PE_SRC_PREBUILD_5V:
            if (vbus_mv >= 4850u && vbus_mv <= 5150u && (!pe->interlock || !fastchg_interlock_has(pe->interlock, FASTCHG_LOCK_FAULT_OVP))) {
                if (pe->pwr && pe->pwr->set_vbus_fet) { (void)pe->pwr->set_vbus_fet(pe->pwr->ctx, true); }
                pe->state = PE_SRC_SEND_CAP; pe->state_ts_ms = now_ms;
            }
            break;
        case PE_SRC_SEND_CAP:
            if (!pe->prl.tx_in_flight) { pe_send_source_caps(pe); pe->state = PE_SRC_WAIT_REQ; pe->state_ts_ms = now_ms; }
            break;
        case PE_SRC_RAMP_VBUS: {
            uint32_t tol = ((uint32_t)pe->src_target_mv * 3u) / 100u;
            if (tol < 150u) { tol = 150u; }
            if (vbus_mv + tol >= pe->src_target_mv && vbus_mv <= (uint32_t)pe->src_target_mv + tol) {
                if (!pe->prl.tx_in_flight) {
                    (void)pd_prl_send_ctrl(&pe->prl, FASTCHG_SOP, PD_CTRL_PS_RDY);
                    pe->flags |= PE_FLAG_CONTRACT;
                    pe->contract_mv = pe->src_target_mv; pe->contract_ma = pe->src_target_ma;
                    pe->state = PE_SRC_READY; pe->state_ts_ms = now_ms;
                }
            } else if ((now_ms - pe->state_ts_ms) >= PD_T_PS_TRANSITION_MS) {
                (void)pd_prl_send_hard_reset(&pe->prl);
            }
            break;
        }
        case PE_SRC_READY:
#if FASTCHG_ENABLE_PD_PPS
            if ((pe->flags & PE_FLAG_PPS) != 0u && (now_ms - pe->pps_hb_ts_ms) >= PD_T_PPS_TIMEOUT_MS) {
                pe->flags &= (uint8_t)(~PE_FLAG_PPS);
                pe->contract_mv = 5000u; pe->contract_ma = 3000u;
                if (pe->pwr && pe->pwr->set_vbus_target) { (void)pe->pwr->set_vbus_target(pe->pwr->ctx, 5000u, 3000u, 15u); }
                (void)pd_prl_send_hard_reset(&pe->prl);
                pe->state = PE_SRC_SEND_CAP; pe->state_ts_ms = now_ms;
            }
#endif
#if FASTCHG_ENABLE_PD_EPR
            if ((pe->flags & PE_FLAG_EPR) != 0u && (now_ms - pe->epr_hb_ts_ms) >= PD_T_EPR_SRC_TIMEOUT_MS) {
                pe->flags &= (uint8_t)(~PE_FLAG_EPR);
                pe->contract_mv = 5000u; pe->contract_ma = 3000u;
                if (pe->pwr && pe->pwr->set_vbus_target) { (void)pe->pwr->set_vbus_target(pe->pwr->ctx, 5000u, 3000u, 15u); }
                (void)pd_prl_send_hard_reset(&pe->prl);
                pe->state = PE_SRC_SEND_CAP; pe->state_ts_ms = now_ms;
            }
#endif
            break;
        case PE_SRC_BLEED_SAFE0V:
            if (vbus_mv <= 800u) {
                if (pe->pwr && pe->pwr->set_vbus_bleed) { (void)pe->pwr->set_vbus_bleed(pe->pwr->ctx, false); }
                if (pe->pwr && pe->pwr->lock_local_power) { (void)pe->pwr->lock_local_power(pe->pwr->ctx, false); }
                if ((now_ms - pe->bleed_start_ms) <= PD_T_SAFE0V_MS) { pe->flags |= PE_FLAG_BLEED_OK; }
                pe->state = PE_STATE_DISABLED;
            } else if ((now_ms - pe->bleed_start_ms) > PD_T_SAFE0V_MS) {
                if (pe->pwr && pe->pwr->set_vbus_bleed) { (void)pe->pwr->set_vbus_bleed(pe->pwr->ctx, false); }
                if (pe->pwr && pe->pwr->lock_local_power) { (void)pe->pwr->lock_local_power(pe->pwr->ctx, false); }
                pe->flags &= (uint8_t)(~PE_FLAG_BLEED_OK); pe->state = PE_STATE_DISABLED;
            }
            break;
#endif
        default: break;
    }
}

#else
typedef int fastchg_pd_pe_disabled_t;
#endif
