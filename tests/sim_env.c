#include <string.h>
#include "sim_env.h"

static uint32_t sim_now_ms(void *ctx) { return ((sim_env_t *)ctx)->now_ms; }
static uint32_t sim_now_us(void *ctx) { return ((sim_env_t *)ctx)->now_ms * 1000u; }

static uint8_t sim_sop_idx(fastchg_sop_t sop) {
    return (sop == FASTCHG_SOP_PRIME) ? 1u : (sop == FASTCHG_SOP_DPRIME) ? 2u : 0u;
}

static void sim_deliver_goodcrc(sim_env_t *env, fastchg_sop_t sop, uint8_t rx_id) {
    uint8_t raw[2];
    uint16_t hdr;
    if (env->drop_goodcrc || !env->dut_prl) { return; }
    hdr = pd_hdr_make(PD_CTRL_GOODCRC, 1u, PD_SPEC_REV_3_X, 1u, rx_id, 0u, 0u);
    pd_le16_write(raw, hdr);
    pd_prl_on_phy_rx(env->dut_prl, sop, raw, 2u);
}

void sim_peer_send_ctrl(sim_env_t *env, fastchg_sop_t sop, uint8_t type) {
    uint8_t raw[2];
    uint8_t idx = sim_sop_idx(sop);
    uint16_t hdr = pd_hdr_make(type, 1u, PD_SPEC_REV_3_X, 1u, env->peer_msg_id[idx], 0u, 0u);
    env->peer_msg_id[idx] = (uint8_t)((env->peer_msg_id[idx] + 1u) & 7u);
    pd_le16_write(raw, hdr);
    pd_prl_on_phy_rx(env->dut_prl, sop, raw, 2u);
}

void sim_peer_send_data(sim_env_t *env, fastchg_sop_t sop, uint8_t type, const uint32_t *objs, uint8_t ndo) {
    uint8_t raw[FASTCHG_PD_MAX_RAW_LEN + 4u];
    if (!env || !objs || ndo > 7u) { return; }
    uint8_t idx = sim_sop_idx(sop);
    uint16_t hdr = pd_hdr_make(type, 1u, PD_SPEC_REV_3_X, 1u, env->peer_msg_id[idx], ndo, 0u);
    uint8_t i;
    env->peer_msg_id[idx] = (uint8_t)((env->peer_msg_id[idx] + 1u) & 7u);
    pd_le16_write(&raw[0], hdr);
    for (i = 0; i < ndo; ++i) { pd_le32_write(&raw[2u + (uint16_t)i * 4u], objs[i]); }
    pd_prl_on_phy_rx(env->dut_prl, sop, raw, (uint16_t)(2u + (uint16_t)ndo * 4u));
}

void sim_peer_send_ext(sim_env_t *env, fastchg_sop_t sop, uint8_t type, const uint8_t *payload, uint16_t len) {
    uint16_t off = 0u;
    uint8_t cnum = 0u;
    uint8_t idx = sim_sop_idx(sop);
    do {
        uint8_t raw[FASTCHG_PD_MAX_RAW_LEN];
        uint16_t rem = (uint16_t)(len - off);
        uint16_t clen = (rem > PD_MAX_CHUNK_BYTES) ? PD_MAX_CHUNK_BYTES : rem;
        uint8_t ndo = (uint8_t)((2u + clen + 3u) / 4u);
        uint16_t hdr = pd_hdr_make(type, 1u, PD_SPEC_REV_3_X, 1u, env->peer_msg_id[idx], ndo, 1u);
        uint16_t ehdr = pd_exthdr_make(1u, cnum, 0u, len);
        env->peer_msg_id[idx] = (uint8_t)((env->peer_msg_id[idx] + 1u) & 7u);
        memset(raw, 0, sizeof(raw));
        pd_le16_write(&raw[0], hdr);
        pd_le16_write(&raw[2], ehdr);
        if (clen > 0u) { memcpy(&raw[4], &payload[off], clen); }
        off = (uint16_t)(off + clen);
        cnum++;
        pd_prl_on_phy_rx(env->dut_prl, sop, raw, (uint16_t)(2u + (uint16_t)ndo * 4u));
    } while (off < len);
}

void sim_peer_send_src_caps_pd33_epr(sim_env_t *env, bool include_epr_flag) {
    uint32_t pdos[7];
    uint32_t flags = (1u << 27) | (include_epr_flag ? (1u << 23) : 0u);
    pdos[0] = pd_pdo_fixed(5000u, 3000u, flags);
    pdos[1] = pd_pdo_fixed(9000u, 3000u, 0u);
    pdos[2] = pd_pdo_fixed(15000u, 3000u, 0u);
    pdos[3] = pd_pdo_fixed(20000u, 5000u, 0u);
    pdos[4] = pd_pdo_spr_pps(3300u, 11000u, 5000u, false);
    pdos[5] = pd_pdo_spr_pps(3300u, 21000u, 5000u, false);
    pdos[6] = pd_pdo_spr_avs(3000u, 3000u);
    sim_peer_send_data(env, FASTCHG_SOP, PD_DATA_SRC_CAP, pdos, 7u);
}

static void sim_handle_cable_tx(sim_env_t *env, fastchg_sop_t sop, uint16_t hdr, const uint8_t *buf, uint16_t len) {
    uint8_t mtype = pd_hdr_type(hdr), ndo = pd_hdr_ndo(hdr), is_ext = pd_hdr_ext(hdr);
    if (!is_ext && mtype == PD_DATA_VDM && ndo >= 1u && len >= 6u) {
        uint32_t vhdr = pd_le32_read(&buf[2]);
        uint8_t cmd = (uint8_t)(vhdr & 0x1Fu);
        if (cmd == PD_VDM_CMD_DISCOVER_ID) {
            uint32_t resp[6];
            uint8_t ptype = env->cable_is_active ? 4u : 3u;
            uint32_t cur = env->cable_is_5a_epr ? 2u : 1u;
            uint32_t vmax = env->cable_is_5a_epr ? 3u : 0u;
            resp[0] = pd_svdm_hdr(PD_SID_USB_PD, 1u, 0u, PD_VDM_CMDTYPE_ACK, cmd);
            resp[1] = ((uint32_t)ptype << 27) | 0x291Au;
            resp[2] = 0x12345678u;
            resp[3] = (0x8801u << 16) | 0x0100u;
            resp[4] = (2u << 21) | (env->cable_is_5a_epr ? (1u << 17) : 0u) | (2u << 13) | (vmax << 9) | (cur << 5) | 3u;
            resp[5] = (1u << 9);
            sim_peer_send_data(env, sop, PD_DATA_VDM, resp, env->cable_is_active ? 6u : 5u);
        } else if (cmd == PD_VDM_CMD_DISCOVER_SVIDS) {
            uint32_t resp[2] = { pd_svdm_hdr(PD_SID_USB_PD, 1u, 0u, PD_VDM_CMDTYPE_ACK, cmd), (0xFF01u << 16) };
            sim_peer_send_data(env, sop, PD_DATA_VDM, resp, 2u);
        } else if (cmd == PD_VDM_CMD_DISCOVER_MODES) {
            uint32_t resp[2] = { pd_svdm_hdr(0xFF01u, 1u, 0u, PD_VDM_CMDTYPE_ACK, cmd), 0x00000045u };
            sim_peer_send_data(env, sop, PD_DATA_VDM, resp, 2u);
        }
    } else if (!is_ext && mtype == PD_CTRL_GET_REVISION) {
        uint32_t rmdo = pd_rmdo_make(3u, 2u, 1u, 1u);
        sim_peer_send_data(env, sop, PD_DATA_REVISION, &rmdo, 1u);
    } else if (is_ext && mtype == PD_EXT_GET_MANUF_INFO) {
        uint8_t midb[16];
        memset(midb, 0, sizeof(midb));
        pd_le16_write(&midb[0], 0x291Au); pd_le16_write(&midb[2], 0x8801u);
        memcpy(&midb[4], "EPR240W-CBL", 11u);
        sim_peer_send_ext(env, sop, PD_EXT_MANUF_INFO, midb, 15u);
    }
}

static void sim_handle_xiaomi_uvdm(sim_env_t *env, const uint32_t *vdos, uint8_t ndo) {
    uint8_t cmd = (uint8_t)(vdos[0] & 0xFFu);
    if (cmd == 0x01u) {
        uint32_t resp[2] = { ((uint32_t)PD_SVID_XIAOMI << 16) | 0x01u, 0x27170120u };
        sim_peer_send_data(env, FASTCHG_SOP, PD_DATA_VDM, resp, 2u);
    } else if (cmd == 0x02u) {
        uint32_t resp[3] = { ((uint32_t)PD_SVID_XIAOMI << 16) | 0x02u, 0x11223344u, 0x55667788u };
        sim_peer_send_data(env, FASTCHG_SOP, PD_DATA_VDM, resp, 3u);
    } else if (cmd == 0x03u && ndo >= 3u) {
        uint8_t nonce[8], exp[8], got[8];
        uint32_t resp[2];
        pd_le32_write(&nonce[0], 0x11223344u); pd_le32_write(&nonce[4], 0x55667788u);
        (void)fastchg_vendor_default_mac(env->mock_vendor_key, nonce, 8u, exp, 8u);
        pd_le32_write(&got[0], vdos[1]); pd_le32_write(&got[4], vdos[2]);
        resp[0] = ((uint32_t)PD_SVID_XIAOMI << 16) | 0x03u;
        resp[1] = (memcmp(exp, got, 8u) == 0) ? 1u : 0u;
        sim_peer_send_data(env, FASTCHG_SOP, PD_DATA_VDM, resp, 2u);
    } else if (cmd == 0x04u) {
        uint32_t resp[2] = { ((uint32_t)PD_SVID_XIAOMI << 16) | 0x04u, (20000u << 16) | 6000u };
        sim_peer_send_data(env, FASTCHG_SOP, PD_DATA_VDM, resp, 2u);
    } else if (cmd == 0x05u && ndo >= 2u) {
        env->xiaomi_set_mv = (vdos[1] >> 16) & 0xFFFFu;
        env->xiaomi_set_ma = vdos[1] & 0xFFFFu;
    } else if (cmd == 0x06u) {
        env->xiaomi_hb_count++;
    }
}

static fastchg_err_t sim_ucpd_init(void *ctx) { (void)ctx; return FASTCHG_OK; }
static fastchg_err_t sim_ucpd_set_cc(void *ctx, fastchg_cc_term_t t) { ((sim_env_t *)ctx)->dut_cc_term = t; return FASTCHG_OK; }
static fastchg_err_t sim_ucpd_sel_cc(void *ctx, fastchg_cc_pin_t p) { ((sim_env_t *)ctx)->dut_polarity = p; return FASTCHG_OK; }
static fastchg_err_t sim_ucpd_get_cc(void *ctx, uint8_t *c1, uint8_t *c2) {
    sim_env_t *e = (sim_env_t *)ctx;
    if (c1) { *c1 = e->cc1_state; }
    if (c2) { *c2 = e->cc2_state; }
    return FASTCHG_OK;
}
static fastchg_err_t sim_ucpd_tx_hrst(void *ctx) { ((sim_env_t *)ctx)->hard_reset_sent = true; return FASTCHG_OK; }
static fastchg_err_t sim_ucpd_tx_crst(void *ctx) { ((sim_env_t *)ctx)->cable_reset_sent = true; return FASTCHG_OK; }
static fastchg_err_t sim_ucpd_tx_frs(void *ctx) { ((sim_env_t *)ctx)->frs_sent = true; return FASTCHG_OK; }
static fastchg_err_t sim_ucpd_en_rx(void *ctx, bool en, bool sp) { (void)sp; ((sim_env_t *)ctx)->rx_enabled = en; return FASTCHG_OK; }
static fastchg_err_t sim_ucpd_bist(void *ctx, bool en) { ((sim_env_t *)ctx)->bist_active = en; return FASTCHG_OK; }

static fastchg_err_t sim_ucpd_tx_packet(void *ctx, fastchg_sop_t sop, const uint8_t *buf, uint16_t len) {
    sim_env_t *env = (sim_env_t *)ctx;
    uint16_t hdr;
    uint8_t mtype, ndo, is_ext, msg_id;

    if (!buf || len < 2u) { return FASTCHG_ERR_INVALID_ARG; }
    hdr = pd_le16_read(buf);
    mtype = pd_hdr_type(hdr); ndo = pd_hdr_ndo(hdr); is_ext = pd_hdr_ext(hdr); msg_id = pd_hdr_msgid(hdr);
    if (!is_ext && ndo == 0u && mtype == PD_CTRL_GOODCRC) { return FASTCHG_OK; }

    env->peer_rx_count++;
    env->peer_last_rx_type = mtype;
    sim_deliver_goodcrc(env, sop, msg_id);
    if (env->drop_goodcrc) { return FASTCHG_OK; }

    if (sop == FASTCHG_SOP_PRIME || sop == FASTCHG_SOP_DPRIME) {
        sim_handle_cable_tx(env, sop, hdr, buf, len);
        return FASTCHG_OK;
    }

    if (is_ext && len >= 4u) {
        uint16_t ehdr = pd_le16_read(&buf[2]);
        uint8_t chunked = pd_exthdr_chunked(ehdr), cnum = pd_exthdr_chunk_num(ehdr), req_c = pd_exthdr_req_chunk(ehdr);
        uint16_t dsize = pd_exthdr_data_size(ehdr);
        if (!req_c && (chunked || dsize <= PD_MAX_CHUNK_BYTES)) {
            uint16_t off = chunked ? (uint16_t)(cnum * PD_MAX_CHUNK_BYTES) : 0u;
            uint16_t clen = (off < dsize) ? (((uint32_t)(dsize - off) > PD_MAX_CHUNK_BYTES) ? PD_MAX_CHUNK_BYTES : (uint16_t)(dsize - off)) : 0u;
            if (off + clen <= FASTCHG_EXT_BUF_SIZE) { memcpy(&env->peer_last_ext_buf[off], &buf[4], clen); }
            if (off + clen < dsize) {
                uint8_t rbuf[6];
                uint16_t rhdr = pd_hdr_make(mtype, 1u, PD_SPEC_REV_3_X, 1u, env->peer_msg_id[0], 1u, 1u);
                uint16_t rehdr = pd_exthdr_make(1u, (uint8_t)(cnum + 1u), 1u, 0u);
                env->peer_msg_id[0] = (uint8_t)((env->peer_msg_id[0] + 1u) & 7u);
                memset(rbuf, 0, sizeof(rbuf));
                pd_le16_write(&rbuf[0], rhdr); pd_le16_write(&rbuf[2], rehdr);
                pd_prl_on_phy_rx(env->dut_prl, FASTCHG_SOP, rbuf, 6u);
                return FASTCHG_OK;
            }
            env->peer_last_ext_len = dsize;
            if (mtype == PD_EXT_EXTENDED_CTRL && dsize >= 2u && env->peer_last_ext_buf[0] == PD_ECDB_EPR_KEEPALIVE) {
                uint8_t ack[2] = { PD_ECDB_EPR_KEEPALIVE_ACK, 0u };
                env->epr_ka_rx_count++;
                sim_peer_send_ext(env, FASTCHG_SOP, PD_EXT_EXTENDED_CTRL, ack, 2u);
            } else if (mtype == PD_EXT_GET_MANUF_INFO) {
                uint8_t midb[16];
                pd_le16_write(&midb[0], 0x2B01u); pd_le16_write(&midb[2], 0x0140u);
                memcpy(&midb[4], "GaN-PD33-240", 12u);
                sim_peer_send_ext(env, FASTCHG_SOP, PD_EXT_MANUF_INFO, midb, 16u);
            }
        }
        return FASTCHG_OK;
    }

    if (!is_ext && ndo == 0u) {
        if (mtype == PD_CTRL_DR_SWAP || mtype == PD_CTRL_PR_SWAP ||
            mtype == PD_CTRL_VCONN_SWAP || mtype == PD_CTRL_FR_SWAP) {
            bool rej = env->peer_reject_next;
            env->peer_reject_next = false;
            sim_peer_send_ctrl(env, FASTCHG_SOP, rej ? PD_CTRL_REJECT : PD_CTRL_ACCEPT);
            if (!rej && (mtype == PD_CTRL_PR_SWAP || mtype == PD_CTRL_FR_SWAP || mtype == PD_CTRL_VCONN_SWAP)) {
                sim_peer_send_ctrl(env, FASTCHG_SOP, PD_CTRL_PS_RDY);
            }
        } else if (mtype == PD_CTRL_GET_REVISION) {
            uint32_t rmdo = pd_rmdo_make(3u, 3u, 1u, 0u);
            sim_peer_send_data(env, FASTCHG_SOP, PD_DATA_REVISION, &rmdo, 1u);
        } else if (mtype == PD_CTRL_GET_SRC_CAP_EXT) {
            uint8_t scedb[25]; memset(scedb, 0, sizeof(scedb));
            pd_le16_write(&scedb[0], 0x2B01u); pd_le16_write(&scedb[2], 0x0140u);
            pd_le32_write(&scedb[4], 0xCAFE0001u);
            scedb[8] = 0x33u; scedb[9] = 0x10u; scedb[23] = 140u; scedb[24] = 240u;
            sim_peer_send_ext(env, FASTCHG_SOP, PD_EXT_SRC_CAP_EXT, scedb, 25u);
        } else if (mtype == PD_CTRL_GET_SRC_INFO) {
            uint32_t sido = (1u << 31) | (140u << 16) | (140u << 8) | 240u;
            sim_peer_send_data(env, FASTCHG_SOP, PD_DATA_SRC_INFO, &sido, 1u);
        } else if (mtype == PD_CTRL_GET_STATUS) {
            uint8_t sdb[7] = { 42u, 0x02u, 0u, 0u, 0u, 0u, 0u };
            sim_peer_send_ext(env, FASTCHG_SOP, PD_EXT_STATUS, sdb, 7u);
        } else if (mtype == PD_CTRL_GET_PPS_STATUS) {
            uint8_t pps[4];
            pd_le16_write(&pps[0], (uint16_t)(env->vbus_mv / 20u));
            pps[2] = 60u; pps[3] = 0u;
            sim_peer_send_ext(env, FASTCHG_SOP, PD_EXT_PPS_STATUS, pps, 4u);
        } else if (mtype == PD_CTRL_GET_COUNTRY_CODES) {
            uint8_t cc[4] = { 4u, 0u, (uint8_t)'C', (uint8_t)'N' };
            sim_peer_send_ext(env, FASTCHG_SOP, PD_EXT_COUNTRY_CODES, cc, 4u);
        }
    } else if (!is_ext && ndo > 0u) {
        if (mtype == PD_DATA_REQUEST || mtype == PD_DATA_EPR_REQUEST) {
            if (env->dut_prl && env->dut_prl->prole == FASTCHG_ROLE_SINK) {
                env->pps_hb_rx_count++;
                if (env->peer_reject_next) {
                    env->peer_reject_next = false;
                    sim_peer_send_ctrl(env, FASTCHG_SOP, PD_CTRL_REJECT);
                } else {
                    sim_peer_send_ctrl(env, FASTCHG_SOP, PD_CTRL_ACCEPT);
                    sim_peer_send_ctrl(env, FASTCHG_SOP, PD_CTRL_PS_RDY);
                }
            }
        } else if (mtype == PD_DATA_EPR_MODE && len >= 6u) {
            uint32_t mdo = pd_le32_read(&buf[2]);
            if ((mdo >> 24) == PD_EPRM_ACTION_ENTER) {
                uint32_t ok = ((uint32_t)PD_EPRM_ACTION_ENTER_OK << 24);
                uint8_t epr_caps[11u * 4u];
                uint32_t p[11];
                uint8_t i;
                memset(p, 0, sizeof(p));
                p[0] = pd_pdo_fixed(5000u, 3000u, (1u << 23));
                p[1] = pd_pdo_fixed(9000u, 3000u, 0u);
                p[2] = pd_pdo_fixed(15000u, 3000u, 0u);
                p[3] = pd_pdo_fixed(20000u, 5000u, 0u);
                p[7] = pd_pdo_fixed(28000u, 5000u, 0u);
                p[8] = pd_pdo_fixed(36000u, 5000u, 0u);
                p[9] = pd_pdo_fixed(48000u, 5000u, 0u);
                p[10] = pd_pdo_epr_avs(15000u, 48000u, 240u);
                for (i = 0; i < 11u; ++i) { pd_le32_write(&epr_caps[i * 4u], p[i]); }
                sim_peer_send_data(env, FASTCHG_SOP, PD_DATA_EPR_MODE, &ok, 1u);
                sim_peer_send_ext(env, FASTCHG_SOP, PD_EXT_EPR_SRC_CAP, epr_caps, sizeof(epr_caps));
            }
        } else if (mtype == PD_DATA_GET_COUNTRY_INFO && len >= 6u) {
            uint8_t ci[6] = { (uint8_t)'C', (uint8_t)'N', 0u, 0u, 0xAAu, 0x55u };
            sim_peer_send_ext(env, FASTCHG_SOP, PD_EXT_COUNTRY_INFO, ci, 6u);
        } else if (mtype == PD_DATA_VDM) {
            uint32_t vdos[7];
            uint8_t i;
            for (i = 0; i < ndo && i < 7u; ++i) { vdos[i] = pd_le32_read(&buf[2u + (uint16_t)i * 4u]); }
            if (((vdos[0] >> 15) & 1u) == 0u && ((vdos[0] >> 16) == PD_SVID_XIAOMI)) {
                sim_handle_xiaomi_uvdm(env, vdos, ndo);
            }
        }
    }
    return FASTCHG_OK;
}

static fastchg_err_t sim_dpdm_set_mode(void *ctx, fastchg_dpdm_hw_mode_t m) { ((sim_env_t *)ctx)->dpdm_mode = m; return FASTCHG_OK; }
static fastchg_err_t sim_dpdm_set_dp(void *ctx, int32_t mv) { ((sim_env_t *)ctx)->dut_dp_mv = mv; return FASTCHG_OK; }
static fastchg_err_t sim_dpdm_set_dm(void *ctx, int32_t mv) { ((sim_env_t *)ctx)->dut_dm_mv = mv; return FASTCHG_OK; }
static fastchg_err_t sim_dpdm_read(void *ctx, uint32_t *dp, uint32_t *dm) {
    sim_env_t *e = (sim_env_t *)ctx;
    if (dp) { *dp = e->peer_dp_mv; }
    if (dm) { *dm = e->peer_dm_mv; }
    return FASTCHG_OK;
}
static fastchg_err_t sim_dpdm_comp(void *ctx, uint32_t mv) { (void)ctx; (void)mv; return FASTCHG_OK; }
static fastchg_err_t sim_dpdm_qc_pulse(void *ctx, bool is_dp, uint16_t us) {
    sim_env_t *e = (sim_env_t *)ctx; (void)us;
    if (is_dp) { e->qc_up_pulses++; } else { e->qc_dn_pulses++; }
    return FASTCHG_OK;
}
static fastchg_err_t sim_dpdm_uart_tx(void *ctx, const uint8_t *buf, uint16_t len) {
    sim_env_t *e = (sim_env_t *)ctx;
    uint8_t addr, mnum, ver, mtype, cmd, plen;
    const uint8_t *pl;
    if (dpdm_ufcs_decode_frame(buf, len, &addr, &mnum, &ver, &mtype, &cmd, &pl, &plen) != FASTCHG_OK) {
        return FASTCHG_ERR_CRC;
    }
    if (mtype == UFCS_MTYPE_CTRL && cmd == UFCS_CTRL_PING) {
        e->uart_rx_len = dpdm_ufcs_encode_frame(e->uart_rx_buf, sizeof(e->uart_rx_buf),
            UFCS_ADDR_SINK, mnum, e->ufcs_ver, UFCS_MTYPE_CTRL, UFCS_CTRL_ACK, NULL, 0u);
    } else if (mtype == UFCS_MTYPE_CTRL && cmd == UFCS_CTRL_GET_OUT_CAP) {
        uint8_t caps[16]; memset(caps, 0, sizeof(caps));
        caps[0] = (1u << 4); caps[1] = 50u;
        caps[2] = (uint8_t)(300u >> 8); caps[3] = (uint8_t)(300u & 0xFFu);
        caps[4] = (uint8_t)(340u >> 8); caps[5] = (uint8_t)(340u & 0xFFu);
        caps[6] = (uint8_t)(550u >> 8); caps[7] = (uint8_t)(550u & 0xFFu);
        caps[8] = (2u << 4); caps[9] = 50u;
        caps[10] = (uint8_t)(400u >> 8); caps[11] = (uint8_t)(400u & 0xFFu);
        caps[12] = (uint8_t)(550u >> 8); caps[13] = (uint8_t)(550u & 0xFFu);
        caps[14] = (uint8_t)(1200u >> 8); caps[15] = (uint8_t)(1200u & 0xFFu);
        e->uart_rx_len = dpdm_ufcs_encode_frame(e->uart_rx_buf, sizeof(e->uart_rx_buf),
            UFCS_ADDR_SINK, mnum, e->ufcs_ver, UFCS_MTYPE_DATA, UFCS_DATA_OUT_CAP, caps, 16u);
    } else if (mtype == UFCS_MTYPE_DATA && cmd == UFCS_DATA_REQUEST) {
        if (e->ufcs_trigger_power_change) {
            uint8_t pc[6] = { (uint8_t)(900u >> 8), (uint8_t)(900u & 0xFFu),
                              (uint8_t)(300u >> 8), (uint8_t)(300u & 0xFFu), 0u, 0u };
            e->uart_rx_len = dpdm_ufcs_encode_frame(e->uart_rx_buf, sizeof(e->uart_rx_buf),
                UFCS_ADDR_SINK, mnum, e->ufcs_ver, UFCS_MTYPE_DATA, UFCS_DATA_POWER_CHANGE, pc, 6u);
        } else {
            e->uart_rx_len = dpdm_ufcs_encode_frame(e->uart_rx_buf, sizeof(e->uart_rx_buf),
                UFCS_ADDR_SINK, mnum, e->ufcs_ver, UFCS_MTYPE_CTRL, UFCS_CTRL_POWER_READY, NULL, 0u);
        }
    } else if (mtype == UFCS_MTYPE_CTRL && cmd == UFCS_CTRL_GET_DEV_INFO) {
        uint8_t di[4] = { 0x01u, 0x02u, 0x29u, 0x1Au };
        e->uart_rx_len = dpdm_ufcs_encode_frame(e->uart_rx_buf, sizeof(e->uart_rx_buf),
            UFCS_ADDR_SINK, mnum, e->ufcs_ver, UFCS_MTYPE_DATA, UFCS_DATA_DEV_INFO, di, 4u);
    } else if (mtype == UFCS_MTYPE_DATA && cmd == UFCS_DATA_VERIFY_REQ && plen >= 16u) {
        uint8_t dom_in[9], sig[8];
        memcpy(dom_in, pl, 8u); dom_in[8] = (uint8_t)'R';
        (void)fastchg_vendor_default_mac(e->mock_vendor_key, dom_in, 9u, sig, 8u);
        e->uart_rx_len = dpdm_ufcs_encode_frame(e->uart_rx_buf, sizeof(e->uart_rx_buf),
            UFCS_ADDR_SINK, mnum, e->ufcs_ver, UFCS_MTYPE_DATA, UFCS_DATA_VERIFY_RESP, sig, 8u);
    } else if (mtype == UFCS_MTYPE_CTRL && cmd == UFCS_CTRL_GET_CABLE) {
        uint8_t ci[4] = { 0x01u, 0x00u, (uint8_t)(500u >> 8), (uint8_t)(500u & 0xFFu) };
        e->uart_rx_len = dpdm_ufcs_encode_frame(e->uart_rx_buf, sizeof(e->uart_rx_buf),
            UFCS_ADDR_SINK, mnum, e->ufcs_ver, UFCS_MTYPE_DATA, UFCS_DATA_CABLE_INFO, ci, 4u);
    } else {
        e->uart_rx_len = dpdm_ufcs_encode_frame(e->uart_rx_buf, sizeof(e->uart_rx_buf),
            UFCS_ADDR_SINK, mnum, e->ufcs_ver, UFCS_MTYPE_CTRL, UFCS_CTRL_ACK, NULL, 0u);
    }
    return FASTCHG_OK;
}
static fastchg_err_t sim_dpdm_uart_rx(void *ctx, uint8_t *buf, uint16_t max_len, uint16_t *out_len) {
    sim_env_t *e = (sim_env_t *)ctx;
    uint16_t n = (e->uart_rx_len > max_len) ? max_len : e->uart_rx_len;
    if (n > 0u) { memcpy(buf, e->uart_rx_buf, n); }
    *out_len = n;
    e->uart_rx_len = 0u;
    return FASTCHG_OK;
}
static fastchg_err_t sim_dpdm_onewire(void *ctx, const uint8_t *tx, uint16_t tx_len,
                                      uint8_t *rx, uint16_t max_rx, uint16_t *out_rx, uint16_t ui_us) {
    sim_env_t *e = (sim_env_t *)ctx;
    (void)ui_us;
    if (e->vendor_mode_vivo && tx_len >= 2u) {
        uint8_t cmd = tx[0];
        if (cmd == 0x10u && max_rx >= 4u) { rx[0] = 0x02u; rx[1] = 0x00u; rx[2] = 20u; rx[3] = 60u; *out_rx = 4u; return FASTCHG_OK; }
        if (cmd == 0x11u && max_rx >= 4u) { rx[0] = 0xDEu; rx[1] = 0xADu; rx[2] = 0xBEu; rx[3] = 0xEFu; *out_rx = 4u; return FASTCHG_OK; }
        if (cmd == 0x12u && tx_len >= 5u && max_rx >= 1u) {
            uint8_t chal[4] = { 0xDEu, 0xADu, 0xBEu, 0xEFu }, exp[4];
            (void)fastchg_vendor_default_mac(e->mock_vendor_key, chal, 4u, exp, 4u);
            rx[0] = (memcmp(exp, &tx[1], 4u) == 0) ? 0x01u : 0x00u;
            *out_rx = 1u; return FASTCHG_OK;
        }
        if (cmd == 0x13u && max_rx >= 1u) { rx[0] = 0x01u; *out_rx = 1u; return FASTCHG_OK; }
        if (cmd == 0x14u && max_rx >= 1u) { e->vivo_hb_count++; rx[0] = 0x01u; *out_rx = 1u; return FASTCHG_OK; }
    }
    if (e->vendor_mode_scp && tx_len >= 3u) {
        if (tx[0] == 0x0Bu && max_rx >= 2u) {
            uint8_t reg = tx[1]; rx[0] = 0x08u;
            if (reg == 0x80u) { rx[1] = 2u; }
            else if (reg == 0x81u) { rx[1] = 110u; }
            else if (reg == 0x82u) { rx[1] = 120u; }
            else if (reg == 0x83u) { rx[1] = 12u; }
            else if (reg == 0x84u) { rx[1] = 36u; }
            else if (reg == 0xA0u) { rx[1] = 0x5Au; }
            else { rx[1] = 0u; }
            *out_rx = 2u; return FASTCHG_OK;
        }
        if (tx[0] == 0x0Cu && tx_len >= 4u && max_rx >= 1u) {
            uint8_t reg = tx[1], val = tx[2];
            if (reg == 0xA1u) {
                uint8_t chal = 0x5Au, exp = 0u;
                (void)fastchg_vendor_default_mac(e->mock_vendor_key, &chal, 1u, &exp, 1u);
                rx[0] = (val == exp) ? 0x08u : 0x00u;
            } else {
                if (reg == 0xB0u) { e->scp_set_mv = (uint32_t)val * 100u; }
                if (reg == 0xB1u) { e->scp_set_ma = (uint32_t)val * 50u; }
                rx[0] = 0x08u;
            }
            *out_rx = 1u; return FASTCHG_OK;
        }
    }
    if (e->vendor_mode_fcp && tx_len >= 4u && tx[0] == 0x0Cu && max_rx >= 1u) { rx[0] = 0x08u; *out_rx = 1u; return FASTCHG_OK; }
    if (e->vendor_mode_afc && tx_len >= 1u && max_rx >= 1u) { rx[0] = tx[0]; *out_rx = 1u; return FASTCHG_OK; }
    *out_rx = 0u;
    return FASTCHG_ERR_TIMEOUT;
}
static fastchg_err_t sim_dpdm_vooc(void *ctx, uint16_t tx_word, uint8_t bits, uint16_t *rx_word) {
    sim_env_t *e = (sim_env_t *)ctx; (void)bits;
    if (tx_word == 0x1A5u) { *rx_word = 0x0001u; return FASTCHG_OK; }
    if (tx_word == 0x1A6u) { *rx_word = 0x0034u; return FASTCHG_OK; }
    if (tx_word == 0x1A7u) { *rx_word = 0x0246u; return FASTCHG_OK; }
    if (tx_word == 0x1AAu) { e->vooc_wdt_count++; *rx_word = 0x0001u; return FASTCHG_OK; }
    *rx_word = 0x0001u;
    return FASTCHG_OK;
}
static bool sim_usb_sof(void *ctx) { return ((sim_env_t *)ctx)->usb_sof; }

static fastchg_err_t sim_pwr_set(void *ctx, uint32_t mv, uint32_t ma, uint16_t slew) {
    sim_env_t *e = (sim_env_t *)ctx; (void)slew;
    e->vbus_mv = mv; e->ibus_ma = (int32_t)ma; return FASTCHG_OK;
}
static fastchg_err_t sim_pwr_fet(void *ctx, bool en) { ((sim_env_t *)ctx)->fet_on = en; return FASTCHG_OK; }
static fastchg_err_t sim_pwr_vconn(void *ctx, fastchg_cc_pin_t p, bool en) { (void)p; ((sim_env_t *)ctx)->vconn_on = en; return FASTCHG_OK; }
static fastchg_err_t sim_pwr_bleed(void *ctx, bool en) {
    sim_env_t *e = (sim_env_t *)ctx;
    e->bleed_on = en;
    if (en) { e->vbus_mv = 500u; }
    return FASTCHG_OK;
}
static fastchg_err_t sim_pwr_pulse(void *ctx, uint32_t ma, uint16_t dur) { (void)ma; (void)dur; ((sim_env_t *)ctx)->load_pulse_count++; return FASTCHG_OK; }
static fastchg_err_t sim_pwr_lock_local(void *c, bool lock) { ((sim_env_t *)c)->local_power_locked = lock; return FASTCHG_OK; }
static fastchg_err_t sim_pwr_read(void *ctx, uint32_t *mv, int32_t *ma, int16_t *tc) {
    sim_env_t *e = (sim_env_t *)ctx;
    if (mv) { *mv = e->vbus_mv; }
    if (ma) { *ma = e->ibus_ma; }
    if (tc) { *tc = e->temp_deci_c; }
    return FASTCHG_OK;
}
static fastchg_err_t sim_mux_set(void *ctx, fastchg_mux_channel_t ch) { ((sim_env_t *)ctx)->mux_ch = ch; return FASTCHG_OK; }
static fastchg_mux_channel_t sim_mux_get(void *ctx) { return ((sim_env_t *)ctx)->mux_ch; }
static uint8_t sim_bms_cnt(void *ctx) { return ((sim_env_t *)ctx)->bat_count; }
static fastchg_err_t sim_bms_info(void *ctx, uint8_t slot, fastchg_battery_info_t *out) {
    sim_env_t *e = (sim_env_t *)ctx;
    if (slot >= e->bat_count) { return FASTCHG_ERR_INVALID_ARG; }
    *out = e->bats[slot];
    return FASTCHG_OK;
}
static fastchg_err_t sim_bms_vdedb_rx(void *ctx, uint32_t hdr, const uint8_t *d, uint16_t len) {
    (void)hdr; (void)d; ((sim_env_t *)ctx)->vdedb_rx_len = (uint8_t)len; return FASTCHG_OK;
}
static fastchg_err_t sim_bms_vdedb_get(void *ctx, uint32_t hdr, uint8_t *out, uint16_t max_len, uint16_t *out_len) {
    (void)ctx; (void)hdr;
    if (max_len < 64u) { return FASTCHG_ERR_OVERFLOW; }
    memset(out, 0x5Au, 64u); *out_len = 64u; return FASTCHG_OK;
}
static fastchg_err_t sim_sec_cb(void *ctx, const uint8_t *req, uint16_t rlen, uint8_t *resp, uint16_t max, uint16_t *out) {
    (void)req; ((sim_env_t *)ctx)->sec_req_count++;
    if (rlen > max) { return FASTCHG_ERR_OVERFLOW; }
    memset(resp, 0xA1u, 16u); *out = 16u; return FASTCHG_OK;
}
static fastchg_err_t sim_fw_cb(void *ctx, const uint8_t *req, uint16_t rlen, uint8_t *resp, uint16_t max, uint16_t *out) {
    (void)req; (void)rlen; ((sim_env_t *)ctx)->fw_req_count++;
    if (max < 8u) { return FASTCHG_ERR_OVERFLOW; }
    memset(resp, 0xF2u, 8u); *out = 8u; return FASTCHG_OK;
}


void sim_env_init(sim_env_t *env, fastchg_ctx_t *fc, pd_typec_port_mode_t mode) {
    fastchg_init_t init;
    memset(env, 0, sizeof(*env));
    env->vbus_mv = 5000u;
    env->temp_deci_c = 280;
    env->ufcs_ver = UFCS_VER_2_0;
    env->bat_count = 2u;
    env->bats[0].flags = FASTCHG_BAT_PRESENT | FASTCHG_BAT_CHARGING;
    env->bats[0].vid = 0x0483u; env->bats[0].pid = 0x1001u;
    env->bats[0].design_cap_dwh = 720u; env->bats[0].full_cap_dwh = 700u;
    env->bats[0].rem_cap_dwh = 350u; env->bats[0].voltage_mv = 8000u;
    strncpy(env->bats[0].serial, "SN-CELL0", sizeof(env->bats[0].serial) - 1u);

    env->bats[1].flags = FASTCHG_BAT_PRESENT | FASTCHG_BAT_IDLE;
    env->bats[1].vid = 0x0483u; env->bats[1].pid = 0x1002u;
    env->bats[1].design_cap_dwh = 720u; env->bats[1].full_cap_dwh = 710u;
    env->bats[1].rem_cap_dwh = 600u; env->bats[1].voltage_mv = 8200u;
    strncpy(env->bats[1].serial, "SN-CELL1", sizeof(env->bats[1].serial) - 1u);

    env->hal_time.now_ms = sim_now_ms; env->hal_time.now_us = sim_now_us; env->hal_time.ctx = env;
    env->hal_ucpd.init = sim_ucpd_init; env->hal_ucpd.set_cc_termination = sim_ucpd_set_cc;
    env->hal_ucpd.select_cc_polarity = sim_ucpd_sel_cc; env->hal_ucpd.get_cc_state = sim_ucpd_get_cc;
    env->hal_ucpd.tx_packet = sim_ucpd_tx_packet; env->hal_ucpd.tx_hard_reset = sim_ucpd_tx_hrst;
    env->hal_ucpd.tx_cable_reset = sim_ucpd_tx_crst; env->hal_ucpd.tx_frs_signal = sim_ucpd_tx_frs;
    env->hal_ucpd.enable_rx = sim_ucpd_en_rx; env->hal_ucpd.set_bist_carrier = sim_ucpd_bist; env->hal_ucpd.ctx = env;

    env->hal_dpdm.set_mode = sim_dpdm_set_mode; env->hal_dpdm.set_dp_mv = sim_dpdm_set_dp;
    env->hal_dpdm.set_dm_mv = sim_dpdm_set_dm; env->hal_dpdm.read_dpdm_mv = sim_dpdm_read;
    env->hal_dpdm.set_comp_thresh_mv = sim_dpdm_comp; env->hal_dpdm.qc_pulse = sim_dpdm_qc_pulse;
    env->hal_dpdm.uart_tx = sim_dpdm_uart_tx; env->hal_dpdm.uart_rx = sim_dpdm_uart_rx;
    env->hal_dpdm.onewire_xfer = sim_dpdm_onewire; env->hal_dpdm.vooc_xfer_word = sim_dpdm_vooc;
    env->hal_dpdm.usb_sof_detected = sim_usb_sof; env->hal_dpdm.ctx = env;

    env->hal_pwr.set_vbus_target = sim_pwr_set; env->hal_pwr.set_vbus_fet = sim_pwr_fet;
    env->hal_pwr.set_vconn = sim_pwr_vconn; env->hal_pwr.set_vbus_bleed = sim_pwr_bleed;
    env->hal_pwr.pulse_load = sim_pwr_pulse; env->hal_pwr.read_telemetry = sim_pwr_read; env->hal_pwr.lock_local_power = sim_pwr_lock_local; env->hal_pwr.ctx = env;

    env->hal_mux.set_channel = sim_mux_set; env->hal_mux.get_channel = sim_mux_get; env->hal_mux.ctx = env;
    env->hal_bms.get_battery_count = sim_bms_cnt; env->hal_bms.get_battery_info = sim_bms_info;
    env->hal_bms.on_vdedb_rx = sim_bms_vdedb_rx; env->hal_bms.get_vdedb_payload = sim_bms_vdedb_get; env->hal_bms.ctx = env;

    memset(&env->hal_cfg, 0, sizeof(env->hal_cfg));
    env->hal_cfg.vid = 0x0483u; env->hal_cfg.pid = 0x5740u; env->hal_cfg.xid = 0x00112233u;
    env->hal_cfg.fw_rev = 0x12u; env->hal_cfg.hw_rev = 0x01u; env->hal_cfg.pdp_w = 65u; env->hal_cfg.max_pdp_w = 100u;
    env->hal_cfg.country_code = (uint16_t)(((uint16_t)'C' << 8) | (uint16_t)'N');
    env->hal_cfg.manufacturer_str = "libfastchg-g0";
    env->hal_cfg.on_security_msg = sim_sec_cb; env->hal_cfg.on_fw_update_msg = sim_fw_cb; env->hal_cfg.ctx = env;

    memset(&init, 0, sizeof(init));
    init.ucpd = &env->hal_ucpd; init.dpdm_hw = &env->hal_dpdm; init.pwr = &env->hal_pwr;
    init.bms = &env->hal_bms; init.cfg = &env->hal_cfg; init.mux = &env->hal_mux;
    init.time_ops = &env->hal_time; init.port_mode = (uint8_t)mode;

    (void)fastchg_init(fc, &init);
    env->dut_prl = &fc->pe.prl;
}

void sim_env_advance_ms(sim_env_t *env, fastchg_ctx_t *fc, uint32_t dt_ms) {
    uint32_t rem = dt_ms;
    while (rem > 0u) {
        uint32_t step = (rem > 5u) ? 5u : rem;
        env->now_ms += step;
        rem -= step;
        fastchg_tick(fc);
    }
}
