#include <string.h>
#include "fastchg/config.h"
#if FASTCHG_ENABLE_PD
#include "fastchg/pd_prl.h"
#include "internal/irq_lock.h"

void pd_decode_pdo(uint8_t pos, uint32_t raw, fastchg_pdo_info_t *out) {
    uint8_t top;
    uint8_t apdo_sub;
    if (!out) {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->pos = pos;
    out->raw = raw;
    if (raw == 0u) {
        return;
    }
    top = (uint8_t)((raw >> 30) & 3u);
    if (top == 0u) {
        out->kind = FASTCHG_PDO_FIXED;
        out->min_mv = (uint16_t)(((raw >> 10) & 0x3FFu) * 50u);
        out->max_mv = out->min_mv;
        out->max_ma = (uint16_t)((raw & 0x3FFu) * 10u);
        out->pdp_w = (uint16_t)(((uint32_t)out->max_mv * (uint32_t)out->max_ma) / 1000000u);
        if (((raw >> 23) & 1u) != 0u) {
            out->flags |= FASTCHG_PDO_FLAG_EPR;
        }
    } else if (top == 1u) {
        uint32_t calc_ma;
        out->kind = FASTCHG_PDO_BATTERY;
        out->min_mv = (uint16_t)(((raw >> 10) & 0x3FFu) * 50u);
        out->max_mv = (uint16_t)(((raw >> 20) & 0x3FFu) * 50u);
        out->pdp_w = (uint16_t)(((raw & 0x3FFu) * 250u) / 1000u);
        calc_ma = (out->min_mv > 0u) ? (((uint32_t)out->pdp_w * 1000000u) / out->min_mv) : 0u;
        out->max_ma = (calc_ma > 65535u) ? 65535u : (uint16_t)calc_ma;
    } else if (top == 2u) {
        out->kind = FASTCHG_PDO_VARIABLE;
        out->min_mv = (uint16_t)(((raw >> 10) & 0x3FFu) * 50u);
        out->max_mv = (uint16_t)(((raw >> 20) & 0x3FFu) * 50u);
        out->max_ma = (uint16_t)((raw & 0x3FFu) * 10u);
        out->pdp_w = (uint16_t)(((uint32_t)out->max_mv * (uint32_t)out->max_ma) / 1000000u);
    } else {
        apdo_sub = (uint8_t)((raw >> 28) & 3u);
        if (apdo_sub == 0u) {
            out->kind = FASTCHG_PDO_SPR_PPS;
            if (((raw >> 27) & 1u) != 0u) {
                out->flags |= FASTCHG_PDO_FLAG_PPS_LIM;
            }
            out->max_mv = (uint16_t)(((raw >> 17) & 0xFFu) * 100u);
            out->min_mv = (uint16_t)(((raw >> 8) & 0xFFu) * 100u);
            out->max_ma = (uint16_t)((raw & 0x7Fu) * 50u);
            out->pdp_w = (uint16_t)(((uint32_t)out->max_mv * (uint32_t)out->max_ma) / 1000000u);
        } else if (apdo_sub == 1u) {
            uint32_t calc_ma;
            out->kind = FASTCHG_PDO_EPR_AVS;
            out->flags |= FASTCHG_PDO_FLAG_EPR;
            out->max_mv = (uint16_t)(((raw >> 17) & 0x1FFu) * 100u);
            out->min_mv = (uint16_t)(((raw >> 8) & 0xFFu) * 100u);
            out->pdp_w = (uint16_t)(raw & 0xFFu);
            (void)calc_ma;
            /* USB PD 3.1/3.2: EPR AVS current limit is min(5A, PDP/V) dynamically per requested voltage */
            out->max_ma = 5000u;
        } else if (apdo_sub == 2u) {
            out->kind = FASTCHG_PDO_SPR_AVS;
            out->min_mv = 9000u;
            out->max_ma = (uint16_t)(((raw >> 10) & 0x3FFu) * 10u);
            out->max_ma_hi = (uint16_t)((raw & 0x3FFu) * 10u);
            out->max_mv = (out->max_ma_hi > 0u) ? 20000u : 15000u;
            out->pdp_w = (out->max_ma_hi > 0u)
                             ? (uint16_t)((20000u * (uint32_t)out->max_ma_hi) / 1000000u)
                             : (uint16_t)((15000u * (uint32_t)out->max_ma) / 1000000u);
        } else {
            out->raw = 0u; /* Reserved APDO subtype (3): invalidate */
        }
    }
}

static uint8_t sop_idx(fastchg_sop_t sop) {
    return (sop == FASTCHG_SOP_PRIME) ? 1u : (sop == FASTCHG_SOP_DPRIME) ? 2u : 0u;
}

static uint32_t prl_now(const pd_prl_t *prl) {
    return (prl->time_ops && prl->time_ops->now_ms) ? prl->time_ops->now_ms(prl->time_ops->ctx) : 0u;
}

static void prl_reset_chunk(pd_prl_t *prl) {
    prl->chunk_state = PRL_CHUNK_IDLE;
    prl->chunk_tx_pending = false;
    prl->chunk_rx_req_pending = false;
}

static fastchg_err_t prl_tx_raw(pd_prl_t *prl, fastchg_sop_t sop, const uint8_t *buf, uint16_t len, bool expect_gcrc) {
    fastchg_err_t err;
    uint32_t irq_state;
    if (!prl || !buf || len == 0u || len > FASTCHG_PD_MAX_RAW_LEN ||
        !prl->ucpd || !prl->ucpd->tx_packet) {
        return FASTCHG_ERR_INVALID_ARG;
    }
    irq_state = fastchg_irq_save();
    if (prl->tx_in_flight) {
        fastchg_irq_restore(irq_state);
        return FASTCHG_ERR_BUSY;
    }
    memset(prl->tx_raw_buf, 0, sizeof(prl->tx_raw_buf));
    {
        uint16_t i;
        for (i = 0; i < len; ++i) { prl->tx_raw_buf[i] = buf[i]; }
    }
    prl->tx_last_sop = sop;
    prl->tx_last_len = len;
    prl->tx_in_flight = true;
    prl->waiting_goodcrc = expect_gcrc;
    prl->tx_retry_cnt = 0u;
    prl->tx_deadline_ms = prl_now(prl) + PD_T_RECEIVE_MS;

    if (prl->wire_tap && len >= 2u) { prl->wire_tap(prl->wire_tap_ctx, true, sop, pd_le16_read(prl->tx_raw_buf), prl->tx_raw_buf, len); }
    err = prl->ucpd->tx_packet(prl->ucpd->ctx, sop, prl->tx_raw_buf, len);
    if (err != FASTCHG_OK) {
        prl->tx_in_flight = false;
        prl->waiting_goodcrc = false;
    }
    fastchg_irq_restore(irq_state);
    return err;
}

static fastchg_err_t prl_send_goodcrc(pd_prl_t *prl, fastchg_sop_t sop, uint8_t rx_id) {
    uint8_t raw[2];
    uint8_t prole = (sop == FASTCHG_SOP) ? (uint8_t)prl->prole : 0u;
    uint8_t drole = (sop == FASTCHG_SOP) ? (uint8_t)prl->drole : 0u;
    uint16_t hdr = pd_hdr_make(PD_CTRL_GOODCRC, drole, prl->spec_rev, prole, rx_id, 0u, 0u);
    pd_le16_write(raw, hdr);
    if (!prl->ucpd || !prl->ucpd->tx_packet) {
        return FASTCHG_ERR_NOT_READY;
    }
    return prl->ucpd->tx_packet(prl->ucpd->ctx, sop, raw, 2u);
}

static fastchg_err_t prl_send_ext_chunk(pd_prl_t *prl, uint8_t chunk_num) {
    uint8_t raw[FASTCHG_PD_MAX_RAW_LEN];
    uint16_t rem, clen, hdr, ehdr;
    uint8_t ndo;
    uint32_t irq_state = fastchg_irq_save();
    uint8_t idx = sop_idx(prl->chunk_sop);
    uint8_t prole = (prl->chunk_sop == FASTCHG_SOP) ? (uint8_t)prl->prole : 0u;
    uint8_t drole = (prl->chunk_sop == FASTCHG_SOP) ? (uint8_t)prl->drole : 0u;

    if (prl->chunk_offset > prl->chunk_total_len) {
        fastchg_irq_restore(irq_state);
        return FASTCHG_ERR_PROTOCOL;
    }
    if (prl->tx_in_flight) {
        fastchg_irq_restore(irq_state);
        return FASTCHG_ERR_BUSY;
    }
    rem = (uint16_t)(prl->chunk_total_len - prl->chunk_offset);
    clen = (rem > PD_MAX_CHUNK_BYTES) ? PD_MAX_CHUNK_BYTES : rem;
    ndo = (uint8_t)((2u + clen + 3u) / 4u);
    if (ndo > 7u) {
        ndo = 7u;
    }

    memset(raw, 0, sizeof(raw));
    hdr = pd_hdr_make(prl->chunk_msg_type, drole, prl->spec_rev, prole,
                      prl->tx_msg_id[idx], ndo, 1u);
    /* USB PD 3.1 §6.2.1.2.1: Chunked-mode ports always set Chunked=1 even for single-chunk <=26B */
    ehdr = pd_exthdr_make(1u, chunk_num, 0u, prl->chunk_total_len);
    pd_le16_write(&raw[0], hdr);
    pd_le16_write(&raw[2], ehdr);
    if (clen > 0u) {
        memcpy(&raw[4], &prl->ext_buf[prl->chunk_offset], clen);
    }
    {
        uint16_t prev_off = prl->chunk_offset;
        uint8_t prev_num = prl->chunk_num_cur;
        pd_prl_chunk_state_t prev_st = prl->chunk_state;
        fastchg_err_t err;
        prl->chunk_offset = (uint16_t)(prl->chunk_offset + clen);
        prl->chunk_num_cur = chunk_num;
        if (prl->chunk_offset < prl->chunk_total_len) {
            prl->chunk_state = PRL_CHUNK_TX_WAIT_REQ;
            prl->chunk_deadline_ms = prl_now(prl) + PD_T_CHUNK_RESP_MS;
        } else {
            prl_reset_chunk(prl);
        }
        err = prl_tx_raw(prl, prl->chunk_sop, raw, (uint16_t)(2u + (uint16_t)ndo * 4u), true);
        if (err != FASTCHG_OK) {
            prl->chunk_offset = prev_off;
            prl->chunk_num_cur = prev_num;
            prl->chunk_state = prev_st;
        }
        fastchg_irq_restore(irq_state);
        return err;
    }
}

static fastchg_err_t prl_send_chunk_req(pd_prl_t *prl, fastchg_sop_t sop, uint8_t ext_type, uint8_t next_chunk) {
    uint8_t raw[6] = { 0u, 0u, 0u, 0u, 0u, 0u };
    uint8_t idx = sop_idx(sop);
    uint8_t prole = (sop == FASTCHG_SOP) ? (uint8_t)prl->prole : 0u;
    uint8_t drole = (sop == FASTCHG_SOP) ? (uint8_t)prl->drole : 0u;
    uint16_t hdr, ehdr;
    if (prl->tx_in_flight) {
        return FASTCHG_ERR_BUSY;
    }
    hdr = pd_hdr_make(ext_type, drole, prl->spec_rev, prole, prl->tx_msg_id[idx], 1u, 1u);
    ehdr = pd_exthdr_make(1u, next_chunk, 1u, 0u);
    pd_le16_write(&raw[0], hdr);
    pd_le16_write(&raw[2], ehdr);
    return prl_tx_raw(prl, sop, raw, 6u, true);
}

void pd_prl_init(pd_prl_t *prl, const fastchg_ucpd_hal_t *ucpd,
                 const fastchg_time_ops_t *time_ops,
                 pd_prl_rx_cb_t rx_cb, pd_prl_event_cb_t evt_cb, void *owner) {
    if (!prl) {
        return;
    }
    memset(prl, 0, sizeof(*prl));
    prl->ucpd = ucpd;
    prl->time_ops = time_ops;
    prl->rx_cb = rx_cb;
    prl->evt_cb = evt_cb;
    prl->cb_owner = owner;
    prl->spec_rev = PD_SPEC_REV_3_X;
    prl->tx_max_retries = 2u;
    pd_prl_reset(prl);
}

void pd_prl_reset(pd_prl_t *prl) {
    if (!prl) {
        return;
    }
    prl->tx_msg_id[0] = 0u;
    prl->tx_msg_id[1] = 0u;
    prl->tx_msg_id[2] = 0u;
    prl->rx_last_id[0] = -1;
    prl->rx_last_id[1] = -1;
    prl->rx_last_id[2] = -1;
    prl->tx_in_flight = false;
    prl->waiting_goodcrc = false;
    prl_reset_chunk(prl);
    prl->chunk_tx_pending = false;
    prl->chunk_rx_req_pending = false;
    prl->chunk_offset = 0u;
    prl->chunk_total_len = 0u;
}

void pd_prl_set_wire_tap(pd_prl_t *prl, pd_prl_wire_tap_t tap, void *user_ctx) {
    if (!prl) { return; }
    prl->wire_tap = tap;
    prl->wire_tap_ctx = user_ctx;
}

void pd_prl_set_roles(pd_prl_t *prl, fastchg_power_role_t prole,
                      fastchg_data_role_t drole, uint8_t spec_rev) {
    if (!prl) {
        return;
    }
    prl->prole = prole;
    prl->drole = drole;
    prl->spec_rev = spec_rev;
    prl->tx_max_retries = (spec_rev >= PD_SPEC_REV_3_X) ? 2u : 3u;
}

fastchg_err_t pd_prl_send_ctrl(pd_prl_t *prl, fastchg_sop_t sop, uint8_t ctrl_type) {
    uint8_t raw[2] = { 0u, 0u };
    uint8_t idx, prole, drole;
    uint32_t irq_state;
    fastchg_err_t err;
    if (!prl) { return FASTCHG_ERR_INVALID_ARG; }
    irq_state = fastchg_irq_save();
    idx = sop_idx(sop);
    prole = (sop == FASTCHG_SOP) ? (uint8_t)prl->prole : 0u;
    drole = (sop == FASTCHG_SOP) ? (uint8_t)prl->drole : 0u;
    if (ctrl_type == PD_CTRL_SOFT_RESET) {
        /* USB PD §6.8.1: Soft_Reset resets MessageIDCounter and clears in-flight TX/chunking */
        prl->tx_msg_id[idx] = 0u;
        prl->rx_last_id[idx] = -1;
        prl->tx_in_flight = false;
        prl->waiting_goodcrc = false;
        prl_reset_chunk(prl);
    } else if (prl->tx_in_flight || prl->chunk_state != PRL_CHUNK_IDLE) {
        fastchg_irq_restore(irq_state);
        return FASTCHG_ERR_BUSY;
    }
    pd_le16_write(raw, pd_hdr_make(ctrl_type, drole, prl->spec_rev, prole, prl->tx_msg_id[idx], 0u, 0u));
    err = prl_tx_raw(prl, sop, raw, 2u, true);
    fastchg_irq_restore(irq_state);
    return err;
}

fastchg_err_t pd_prl_send_data(pd_prl_t *prl, fastchg_sop_t sop, uint8_t data_type,
                               const uint32_t *objs, uint8_t ndo) {
    uint8_t raw[FASTCHG_PD_MAX_RAW_LEN];
    uint8_t idx, prole, drole, i;
    uint32_t irq_state;
    fastchg_err_t err;
    memset(raw, 0, sizeof(raw));
    if (!prl || !objs || ndo == 0u || ndo > 7u) { return FASTCHG_ERR_INVALID_ARG; }
    irq_state = fastchg_irq_save();
    idx = sop_idx(sop);
    prole = (sop == FASTCHG_SOP) ? (uint8_t)prl->prole : 0u;
    drole = (sop == FASTCHG_SOP) ? (uint8_t)prl->drole : 0u;
    if (prl->tx_in_flight || prl->chunk_state != PRL_CHUNK_IDLE) {
        fastchg_irq_restore(irq_state);
        return FASTCHG_ERR_BUSY;
    }
    pd_le16_write(&raw[0], pd_hdr_make(data_type, drole, prl->spec_rev, prole, prl->tx_msg_id[idx], ndo, 0u));
    for (i = 0; i < ndo; ++i) {
        pd_le32_write(&raw[2u + (uint16_t)i * 4u], objs[i]);
    }
    err = prl_tx_raw(prl, sop, raw, (uint16_t)(2u + (uint16_t)ndo * 4u), true);
    fastchg_irq_restore(irq_state);
    return err;
}

fastchg_err_t pd_prl_send_ext(pd_prl_t *prl, fastchg_sop_t sop, uint8_t ext_type,
                              const uint8_t *payload, uint16_t len) {
    uint32_t irq_state;
    fastchg_err_t err;
    if (!prl || len > FASTCHG_EXT_BUF_SIZE || (len > 0u && !payload)) {
        return FASTCHG_ERR_INVALID_ARG;
    }
    irq_state = fastchg_irq_save();
    if (prl->tx_in_flight || prl->chunk_state != PRL_CHUNK_IDLE) {
        fastchg_irq_restore(irq_state);
        return FASTCHG_ERR_BUSY;
    }
    prl->chunk_sop = sop;
    prl->chunk_msg_type = ext_type;
    prl->chunk_total_len = len;
    prl->chunk_offset = 0u;
    if (len > 0u) {
        memcpy(prl->ext_buf, payload, len);
    } else {
        memset(prl->ext_buf, 0, sizeof(prl->ext_buf));
    }
    err = prl_send_ext_chunk(prl, 0u);
    fastchg_irq_restore(irq_state);
    return err;
}

fastchg_err_t pd_prl_send_hard_reset(pd_prl_t *prl) {
    if (!prl || !prl->ucpd || !prl->ucpd->tx_hard_reset) { return FASTCHG_ERR_INVALID_ARG; }
    pd_prl_reset(prl);
    return prl->ucpd->tx_hard_reset(prl->ucpd->ctx);
}

fastchg_err_t pd_prl_send_cable_reset(pd_prl_t *prl) {
    if (!prl || !prl->ucpd || !prl->ucpd->tx_cable_reset) { return FASTCHG_ERR_INVALID_ARG; }
    prl->tx_msg_id[1] = 0u; prl->tx_msg_id[2] = 0u;
    prl->rx_last_id[1] = -1; prl->rx_last_id[2] = -1;
    if (prl->tx_last_sop != FASTCHG_SOP) {
        prl->tx_in_flight = false;
        prl->waiting_goodcrc = false;
    }
    if (prl->chunk_sop != FASTCHG_SOP) {
        prl_reset_chunk(prl);
    }
    return prl->ucpd->tx_cable_reset(prl->ucpd->ctx);
}

void pd_prl_on_phy_tx_done(pd_prl_t *prl, fastchg_err_t err) {
    if (!prl) { return; }
    if (err != FASTCHG_OK) {
        /* USB PD §6.7.1.1: retry bus collision (TXMSGDISC/TXMSGABT -> FASTCHG_ERR_BUSY) before failing */
        if (err == FASTCHG_ERR_BUSY && prl->waiting_goodcrc && prl->tx_retry_cnt < prl->tx_max_retries) {
            prl->tx_deadline_ms = prl_now(prl);
            return;
        }
        prl->tx_in_flight = false;
        prl->waiting_goodcrc = false;
        prl_reset_chunk(prl);
        prl->chunk_offset = 0u;
        if (prl->evt_cb) { prl->evt_cb(prl->cb_owner, err, false); }
    }
}

void pd_prl_on_phy_hard_reset(pd_prl_t *prl) {
    if (!prl) { return; }
    pd_prl_reset(prl);
    if (prl->evt_cb) { prl->evt_cb(prl->cb_owner, FASTCHG_OK, true); }
}

void pd_prl_on_phy_rx(pd_prl_t *prl, fastchg_sop_t sop, const uint8_t *raw, uint16_t len) {
    uint16_t hdr;
    uint8_t idx, msg_id, ndo, mtype, is_ext;
    pd_prl_msg_t msg;

    if (!prl || !raw || len < 2u) {
        if (prl) { prl->stat_rx_err++; }
        return;
    }

    hdr = pd_le16_read(raw);
    if (prl->wire_tap) { prl->wire_tap(prl->wire_tap_ctx, false, sop, hdr, raw, len); }
    idx = sop_idx(sop);
    msg_id = pd_hdr_msgid(hdr);
    ndo = pd_hdr_ndo(hdr);
    mtype = pd_hdr_type(hdr);
    is_ext = pd_hdr_ext(hdr);

    if (is_ext == 0u && ndo == 0u && mtype == PD_CTRL_GOODCRC) {
        if (prl->waiting_goodcrc && sop == prl->tx_last_sop && msg_id == prl->tx_msg_id[idx]) {
            prl->tx_msg_id[idx] = (uint8_t)((prl->tx_msg_id[idx] + 1u) & 7u);
            prl->tx_in_flight = false;
            prl->waiting_goodcrc = false;
            prl->stat_tx_ok++;
            if (prl->evt_cb) { prl->evt_cb(prl->cb_owner, FASTCHG_OK, false); }
        }
        return;
    }

    if (len < (uint16_t)(2u + (uint16_t)ndo * 4u)) {
        prl->stat_rx_err++;
        return;
    }

    (void)prl_send_goodcrc(prl, sop, msg_id);

    if (is_ext == 0u && ndo == 0u && mtype == PD_CTRL_SOFT_RESET) {
        prl->rx_last_id[idx] = (int8_t)msg_id;
        prl->tx_msg_id[idx] = 0u;
        prl->tx_in_flight = false;
        prl->waiting_goodcrc = false;
        prl_reset_chunk(prl);
    } else if (prl->rx_last_id[idx] == (int8_t)msg_id) {
        return;
    } else {
        prl->rx_last_id[idx] = (int8_t)msg_id;
    }

    prl->stat_rx_ok++;

    if (is_ext != 0u) {
        uint16_t ehdr, dsize, avail;
        uint8_t chunked, cnum, req_c;

        if (ndo == 0u || len < 4u) { prl->stat_rx_err++; return; }
        ehdr = pd_le16_read(&raw[2]);
        chunked = pd_exthdr_chunked(ehdr);
        cnum = pd_exthdr_chunk_num(ehdr);
        req_c = pd_exthdr_req_chunk(ehdr);
        dsize = pd_exthdr_data_size(ehdr);

        /* Reject malformed extended header combinations per USB PD §6.2.1.2 */
        if ((chunked == 0u && req_c != 0u) ||
            (chunked != 0u && req_c == 0u && dsize <= PD_MAX_CHUNK_BYTES && cnum != 0u)) {
            prl->stat_rx_err++;
            return;
        }

        if (chunked != 0u && req_c != 0u) {
            if (prl->chunk_state == PRL_CHUNK_TX_WAIT_REQ &&
                sop == prl->chunk_sop && mtype == prl->chunk_msg_type &&
                cnum == (uint8_t)(prl->chunk_num_cur + 1u)) {
                if (prl_send_ext_chunk(prl, cnum) == FASTCHG_ERR_BUSY) {
                    prl->chunk_tx_pending = true;
                    prl->chunk_tx_pending_num = cnum;
                }
            } else {
                prl_reset_chunk(prl);
                prl->stat_rx_err++;
            }
            return;
        }

        if (dsize > FASTCHG_EXT_BUF_SIZE) {
            prl_reset_chunk(prl);
            prl->stat_rx_err++;
            return;
        }

        if (chunked == 0u && dsize > PD_MAX_CHUNK_BYTES) {
            prl->stat_rx_err++;
            return;
        }
        avail = (uint16_t)((uint16_t)ndo * 4u - 2u);
        if (chunked == 0u || dsize <= PD_MAX_CHUNK_BYTES) {
            if (dsize > avail || len < (uint16_t)(4u + dsize)) { prl->stat_rx_err++; return; }
            /* Protect active chunked TX/RX buffer from being clobbered by a short extended packet */
            if (prl->chunk_state == PRL_CHUNK_IDLE) {
                if (dsize > 0u) { memcpy(prl->ext_buf, &raw[4], dsize); }
                else { memset(prl->ext_buf, 0, sizeof(prl->ext_buf)); }
            }
            memset(&msg, 0, sizeof(msg));
            msg.sop = sop;
            msg.header = hdr;
            msg.is_extended = true;
            msg.data_len = dsize;
            msg.data = (dsize > 0u) ? &raw[4] : NULL;
            if (prl->rx_cb) { prl->rx_cb(prl->cb_owner, &msg); }
            return;
        }

        if (cnum == 0u) {
            if (prl->chunk_state == PRL_CHUNK_TX_WAIT_REQ) {
                prl->stat_rx_err++;
                return;
            }
            prl->chunk_state = PRL_CHUNK_RX_WAIT_CHUNK;
            prl->chunk_sop = sop;
            prl->chunk_msg_type = mtype;
            prl->chunk_total_len = dsize;
            prl->chunk_offset = 0u;
            prl->chunk_num_cur = 0u;
        } else {
            if (prl->chunk_state != PRL_CHUNK_RX_WAIT_CHUNK ||
                sop != prl->chunk_sop || mtype != prl->chunk_msg_type ||
                cnum != (uint8_t)(prl->chunk_num_cur + 1u) ||
                dsize != prl->chunk_total_len) {
                prl_reset_chunk(prl);
                prl->chunk_offset = 0u;
                prl->stat_rx_err++;
                return;
            }
            prl->chunk_num_cur = cnum;
        }

        {
            uint16_t rem = (uint16_t)(prl->chunk_total_len - prl->chunk_offset);
            uint16_t copy_n = (rem > PD_MAX_CHUNK_BYTES) ? PD_MAX_CHUNK_BYTES : rem;
            if (copy_n > avail || len < (uint16_t)(4u + copy_n) || (uint32_t)prl->chunk_offset + copy_n > FASTCHG_EXT_BUF_SIZE) {
                prl_reset_chunk(prl);
                prl->chunk_offset = 0u;
                prl->stat_rx_err++;
                return;
            }
            memcpy(&prl->ext_buf[prl->chunk_offset], &raw[4], copy_n);
            prl->chunk_offset = (uint16_t)(prl->chunk_offset + copy_n);
        }

        if (prl->chunk_offset < prl->chunk_total_len) {
            prl->chunk_deadline_ms = prl_now(prl) + PD_T_CHUNK_RESP_MS;
            if (prl_send_chunk_req(prl, sop, mtype, (uint8_t)(prl->chunk_num_cur + 1u)) == FASTCHG_ERR_BUSY) {
                prl->chunk_rx_req_pending = true;
                prl->chunk_rx_req_num = (uint8_t)(prl->chunk_num_cur + 1u);
            }
            return;
        }

        prl_reset_chunk(prl);
        memset(&msg, 0, sizeof(msg));
        msg.sop = sop;
        msg.header = hdr;
        msg.is_extended = true;
        msg.data_len = prl->chunk_total_len;
        msg.data = prl->ext_buf;
        if (prl->rx_cb) { prl->rx_cb(prl->cb_owner, &msg); }
        return;
    }

    memset(&msg, 0, sizeof(msg));
    msg.sop = sop;
    msg.header = hdr;
    msg.is_extended = false;
    msg.data_len = (uint16_t)((uint16_t)ndo * 4u);
    if (msg.data_len > 0u) {
        msg.data = (msg.data_len > 0u) ? &raw[2] : NULL;
    }
    if (prl->rx_cb) {
        prl->rx_cb(prl->cb_owner, &msg);
    }
}

void pd_prl_tick(pd_prl_t *prl, uint32_t now_ms) {
    bool notify_timeout = false;
    bool notify_chunk_timeout = false;
    uint32_t irq_state;
    if (!prl) { return; }
    irq_state = fastchg_irq_save();
    if (prl->waiting_goodcrc && (int32_t)(now_ms - prl->tx_deadline_ms) >= 0) {
        if (prl->tx_retry_cnt < prl->tx_max_retries) {
            fastchg_err_t tx_rc = FASTCHG_OK;
            if (prl->ucpd && prl->ucpd->tx_packet) {
                tx_rc = prl->ucpd->tx_packet(prl->ucpd->ctx, prl->tx_last_sop,
                                             prl->tx_raw_buf, prl->tx_last_len);
            }
            /* Always consume one retry slot and advance the deadline, even when the PHY
               reports BUSY (TX channel still occupied). Otherwise a persistently busy
               PHY would neither retry-limit nor time out and the PRL would livelock. */
            prl->tx_retry_cnt++;
            prl->tx_deadline_ms = now_ms + PD_T_RECEIVE_MS;
            if (tx_rc != FASTCHG_ERR_BUSY) {
                prl->stat_tx_retry++;
            }
        } else {
            prl->tx_in_flight = false;
            prl->waiting_goodcrc = false;
            prl_reset_chunk(prl);
            notify_timeout = true;
        }
    }
    if (!prl->tx_in_flight && prl->chunk_state != PRL_CHUNK_IDLE) {
        if (prl->chunk_tx_pending) {
            prl->chunk_tx_pending = false;
            if (prl_send_ext_chunk(prl, prl->chunk_tx_pending_num) == FASTCHG_ERR_BUSY) {
                prl->chunk_tx_pending = true;
            }
        } else if (prl->chunk_rx_req_pending) {
            prl->chunk_rx_req_pending = false;
            if (prl_send_chunk_req(prl, prl->chunk_sop, prl->chunk_msg_type, prl->chunk_rx_req_num) == FASTCHG_ERR_BUSY) {
                prl->chunk_rx_req_pending = true;
            }
        }
    }
    if (prl->chunk_state != PRL_CHUNK_IDLE && (int32_t)(now_ms - prl->chunk_deadline_ms) >= 0) {
        prl_reset_chunk(prl);
        prl->chunk_tx_pending = false;
        prl->chunk_rx_req_pending = false;
        prl->chunk_offset = 0u;
        prl->stat_rx_err++;
        notify_chunk_timeout = true;
    }
    fastchg_irq_restore(irq_state);
    if ((notify_timeout || notify_chunk_timeout) && prl->evt_cb) {
        prl->evt_cb(prl->cb_owner, FASTCHG_ERR_TIMEOUT, false);
    }
}

#else
typedef int fastchg_pd_prl_disabled_t;
#endif
