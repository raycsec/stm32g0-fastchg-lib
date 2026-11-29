#include <string.h>
#include "fastchg/config.h"
#if FASTCHG_ENABLE_PD
#include "fastchg/pd_ext_msgs.h"
#include "fastchg/pd_defs.h"

void pd_ext_init(pd_ext_engine_t *eng, const fastchg_cfg_ops_t *cfg,
                 const fastchg_bms_ops_t *bms, const fastchg_power_ops_t *pwr) {
    if (!eng) { return; }
    memset(eng, 0, sizeof(*eng));
    eng->cfg = cfg;
    eng->bms = bms;
    eng->pwr = pwr;
    eng->active_source_pdp_w = cfg ? cfg->pdp_w : 65u;
}

#if FASTCHG_ENABLE_PD_EXT_MSGS
#if FASTCHG_ENABLE_PD_EXT_CAPS_INFO
static uint16_t copy_str_bounded(uint8_t *dst, uint16_t max_len, const char *src) {
    uint16_t n = 0u;
    if (!src || max_len == 0u) { return 0u; }
    while (n < max_len && src[n] != '\0') {
        dst[n] = (uint8_t)src[n];
        n++;
    }
    return n;
}

static void build_scedb(const pd_ext_engine_t *eng, uint8_t out[25]) {
    uint16_t vid = eng->cfg ? eng->cfg->vid : 0x0483u;
    uint16_t pid = eng->cfg ? eng->cfg->pid : 0x5740u;
    uint32_t xid = eng->cfg ? eng->cfg->xid : 0u;
    uint8_t bat_cnt = (eng->bms && eng->bms->get_battery_count) ? eng->bms->get_battery_count(eng->bms->ctx) : 0u;
    memset(out, 0, 25u);
    pd_le16_write(&out[0], vid);
    pd_le16_write(&out[2], pid);
    pd_le32_write(&out[4], xid);
    out[8]  = eng->cfg ? eng->cfg->fw_rev : 0x10u;
    out[9]  = eng->cfg ? eng->cfg->hw_rev : 0x10u;
    out[11] = 2u;
    out[12] = 0x01u;
    /* USB PD 3.1 Table 6-52: Byte 21 = Source Inputs, Byte 22 = Number of Batteries/Slots */
    out[21] = 0x02u;
    out[22] = (uint8_t)(bat_cnt & 0x0Fu);
    out[23] = (eng->active_source_pdp_w > 100u) ? 100u : eng->active_source_pdp_w;
    out[24] = eng->cfg ? eng->cfg->max_pdp_w : eng->active_source_pdp_w;
}

static void build_skedb(const pd_ext_engine_t *eng, uint8_t out[24]) {
    uint16_t vid = eng->cfg ? eng->cfg->vid : 0x0483u;
    uint16_t pid = eng->cfg ? eng->cfg->pid : 0x5740u;
    uint32_t xid = eng->cfg ? eng->cfg->xid : 0u;
    uint8_t bat_cnt = (eng->bms && eng->bms->get_battery_count) ? eng->bms->get_battery_count(eng->bms->ctx) : 0u;
    memset(out, 0, 24u);
    pd_le16_write(&out[0], vid);
    pd_le16_write(&out[2], pid);
    pd_le32_write(&out[4], xid);
    out[8]  = eng->cfg ? eng->cfg->fw_rev : 0x10u;
    out[9]  = eng->cfg ? eng->cfg->hw_rev : 0x10u;
    out[10] = 0x01u; out[11] = 0x01u; out[14] = 0x01u;
    out[16] = (uint8_t)((bat_cnt & 0x0Fu) << 4);
    out[17] = 0x01u;
    out[18] = 5u; out[19] = 65u; out[20] = 100u;
    out[21] = 28u; out[22] = 100u; out[23] = 240u;
}

#endif

#if FASTCHG_ENABLE_PD_EXT_STATUS
static void build_sdb(const pd_ext_engine_t *eng, uint8_t out[7]) {
    uint32_t vbus_mv = 5000u;
    int32_t ibus_ma = 0;
    int16_t temp_deci_c = 250;
    memset(out, 0, 7u);
    if (eng->pwr && eng->pwr->read_telemetry) {
        (void)eng->pwr->read_telemetry(eng->pwr->ctx, &vbus_mv, &ibus_ma, &temp_deci_c);
    }
    out[0] = (temp_deci_c > 0) ? (uint8_t)(temp_deci_c / 10) : 0u;
    out[1] = 0x02u; out[2] = 0x01u;
    out[3] = eng->local_event_flags;
    out[4] = eng->local_temp_status;
}

static void build_ppssdb(const pd_ext_engine_t *eng, uint8_t out[4]) {
    uint32_t vbus_mv = 5000u;
    int32_t ibus_ma = 0;
    int16_t temp_deci_c = 250;
    memset(out, 0, 4u);
    if (eng->pwr && eng->pwr->read_telemetry) {
        (void)eng->pwr->read_telemetry(eng->pwr->ctx, &vbus_mv, &ibus_ma, &temp_deci_c);
    }
    if (ibus_ma < 0) { ibus_ma = -ibus_ma; }
    pd_le16_write(&out[0], (uint16_t)(vbus_mv / 20u));
    out[2] = (uint8_t)((uint32_t)ibus_ma / 50u);
    out[3] = eng->local_pps_flags;
}

#endif

#if FASTCHG_ENABLE_PD_EXT_BATTERY
static bool map_bat_ref(uint8_t ref, uint8_t *out_slot) {
    if (ref >= 8u || !out_slot) { return false; }
    *out_slot = (ref >= 4u) ? (uint8_t)(ref - 4u) : ref;
    return true;
}

static uint32_t build_bsdo(const pd_ext_engine_t *eng, uint8_t ref) {
    uint8_t slot = 0u;
    fastchg_battery_info_t bi;
    uint32_t info = 0u;
    if (!map_bat_ref(ref, &slot)) {
        return (0xFFFFu << 16) | (1u << 8);
    }
    memset(&bi, 0, sizeof(bi));
    if (eng->bms && eng->bms->get_battery_info &&
        eng->bms->get_battery_info(eng->bms->ctx, slot, &bi) == FASTCHG_OK) {
        if ((bi.flags & FASTCHG_BAT_PRESENT) != 0u) {
            info |= (1u << 1);
            if ((bi.flags & FASTCHG_BAT_DISCHARGING) != 0u) {
                info |= (1u << 2);
            } else if ((bi.flags & FASTCHG_BAT_IDLE) != 0u) {
                info |= (2u << 2);
            }
        }
        return ((uint32_t)bi.rem_cap_dwh << 16) | (info << 8);
    }
    return (0xFFFFu << 16) | (1u << 8);
}

static void build_bcdb(const pd_ext_engine_t *eng, uint8_t ref, uint8_t out[9]) {
    uint8_t slot = 0u;
    fastchg_battery_info_t bi;
    memset(out, 0, 9u);
    if (!map_bat_ref(ref, &slot)) {
        out[8] = 0x01u;
        return;
    }
    memset(&bi, 0, sizeof(bi));
    if (eng->bms && eng->bms->get_battery_info &&
        eng->bms->get_battery_info(eng->bms->ctx, slot, &bi) == FASTCHG_OK &&
        (bi.flags & FASTCHG_BAT_PRESENT) != 0u) {
        pd_le16_write(&out[0], bi.vid);
        pd_le16_write(&out[2], bi.pid);
        pd_le16_write(&out[4], bi.design_cap_dwh);
        pd_le16_write(&out[6], bi.full_cap_dwh);
        out[8] = 0x00u;
    } else {
        out[8] = 0x01u;
    }
}

#endif

#if FASTCHG_ENABLE_PD_EXT_CAPS_INFO
static uint16_t build_midb(const pd_ext_engine_t *eng, uint8_t target, uint8_t ref, uint8_t out[26]) {
    uint16_t vid = eng->cfg ? eng->cfg->vid : 0x0483u;
    uint16_t pid = eng->cfg ? eng->cfg->pid : 0x5740u;
    uint16_t slen;
    memset(out, 0, 26u);
    if (target == 1u && ref < 8u && eng->bms && eng->bms->get_battery_info) {
        fastchg_battery_info_t bi;
        uint8_t slot = (ref >= 4u) ? (uint8_t)(ref - 4u) : ref;
        memset(&bi, 0, sizeof(bi));
        if (eng->bms->get_battery_info(eng->bms->ctx, slot, &bi) == FASTCHG_OK &&
            (bi.flags & FASTCHG_BAT_PRESENT) != 0u) {
            pd_le16_write(&out[0], bi.vid);
            pd_le16_write(&out[2], bi.pid);
            slen = copy_str_bounded(&out[4], 21u, bi.serial);
            out[4u + slen] = '\0';
            return (uint16_t)(4u + slen + 1u);
        }
    }
    pd_le16_write(&out[0], vid);
    pd_le16_write(&out[2], pid);
    slen = copy_str_bounded(&out[4], 21u,
                            (eng->cfg && eng->cfg->manufacturer_str) ? eng->cfg->manufacturer_str : "libfastchg-g0");
    out[4u + slen] = '\0';
    return (uint16_t)(4u + slen + 1u);
}

#endif

#if FASTCHG_ENABLE_PD_EXT_STATUS
static uint32_t build_sido(const pd_ext_engine_t *eng) {
    uint8_t max_pdp = eng->cfg ? eng->cfg->max_pdp_w : 65u;
    uint8_t pres_pdp = eng->active_source_pdp_w;
    uint32_t port_type = eng->local_shared_capacity ? 0u : (1u << 31);
    return port_type | ((uint32_t)pres_pdp << 16) | ((uint32_t)pres_pdp << 8) | (uint32_t)max_pdp;
}
#endif
#endif

bool pd_ext_handle_rx(pd_ext_engine_t *eng, pd_prl_t *prl, const pd_prl_msg_t *msg,
                      fastchg_pdo_info_t *peer_epr_pdos_out, uint8_t *peer_epr_cnt_io) {
    uint8_t mtype, ndo;
    (void)peer_epr_pdos_out;
    (void)peer_epr_cnt_io;
    if (!eng || !prl || !msg) { return false; }
    mtype = pd_hdr_type(msg->header);
    ndo = pd_hdr_ndo(msg->header);

    /* Unstructured VDM always routed even if extended messages are stripped */
    if (!msg->is_extended && ndo > 0u && mtype == PD_DATA_VDM) {
        uint32_t vdos[7];
        uint8_t i;
        uint32_t vhdr;
        uint16_t svid;
        if (ndo > 7u) { return true; }
        for (i = 0; i < ndo; ++i) {
            vdos[i] = pd_le32_read(&msg->data[(uint16_t)i * 4u]);
        }
        vhdr = vdos[0];
        svid = (uint16_t)(vhdr >> 16);
        if (((vhdr >> 15) & 1u) == 0u) {
            if (eng->uvdm_rx_cb) {
                eng->uvdm_rx_cb(eng->uvdm_user_ctx, svid, vdos, ndo);
            }
            return true;
        }
#if FASTCHG_ENABLE_PD_SVDM
        if (msg->sop == FASTCHG_SOP && ((vhdr >> 6) & 3u) == PD_VDM_CMDTYPE_REQ) {
            uint8_t cmd = (uint8_t)(vhdr & 0x1Fu);
            uint32_t resp[4];
            uint16_t vid = eng->cfg ? eng->cfg->vid : 0x0483u;
            uint16_t pid = eng->cfg ? eng->cfg->pid : 0x5740u;
            uint32_t xid = eng->cfg ? eng->cfg->xid : 0u;
            if (cmd == PD_VDM_CMD_DISCOVER_ID) {
                resp[0] = pd_svdm_hdr(PD_SID_USB_PD, 1u, 0u, PD_VDM_CMDTYPE_ACK, cmd);
                resp[1] = (1u << 31) | (1u << 30) | (2u << 27) | (uint32_t)vid;
                resp[2] = xid;
                resp[3] = ((uint32_t)pid << 16) | 0x0100u;
                (void)pd_prl_send_data(prl, FASTCHG_SOP, PD_DATA_VDM, resp, 4u);
                return true;
            }
            if (cmd == PD_VDM_CMD_DISCOVER_SVIDS) {
                resp[0] = pd_svdm_hdr(PD_SID_USB_PD, 1u, 0u, PD_VDM_CMDTYPE_ACK, cmd);
                resp[1] = ((uint32_t)vid << 16);
                (void)pd_prl_send_data(prl, FASTCHG_SOP, PD_DATA_VDM, resp, 2u);
                return true;
            }
            if (cmd == PD_VDM_CMD_DISCOVER_MODES) {
                resp[0] = pd_svdm_hdr(svid, 1u, 0u, PD_VDM_CMDTYPE_ACK, cmd);
                resp[1] = 1u;
                (void)pd_prl_send_data(prl, FASTCHG_SOP, PD_DATA_VDM, resp, 2u);
                return true;
            }
            if (cmd == PD_VDM_CMD_ENTER_MODE || cmd == PD_VDM_CMD_EXIT_MODE) {
                resp[0] = pd_svdm_hdr(svid, 1u, (uint8_t)((vhdr >> 8) & 7u), PD_VDM_CMDTYPE_ACK, cmd);
                (void)pd_prl_send_data(prl, FASTCHG_SOP, PD_DATA_VDM, resp, 1u);
                return true;
            }
        }
#endif
        return false;
    }

#if FASTCHG_ENABLE_PD_EXT_MSGS
    if (!msg->is_extended && ndo == 0u) {
        switch (mtype) {
#if FASTCHG_ENABLE_PD_EXT_CAPS_INFO
            case PD_CTRL_GET_SRC_CAP_EXT: {
                uint8_t buf[25]; build_scedb(eng, buf);
                (void)pd_prl_send_ext(prl, msg->sop, PD_EXT_SRC_CAP_EXT, buf, 25u);
                return true;
            }
            case PD_CTRL_GET_SNK_CAP_EXT: {
                uint8_t buf[24]; build_skedb(eng, buf);
                (void)pd_prl_send_ext(prl, msg->sop, PD_EXT_SNK_CAP_EXT, buf, 24u);
                return true;
            }
#endif
#if FASTCHG_ENABLE_PD_EXT_STATUS
            case PD_CTRL_GET_STATUS: {
                uint8_t buf[7]; build_sdb(eng, buf);
                (void)pd_prl_send_ext(prl, msg->sop, PD_EXT_STATUS, buf, 7u);
                return true;
            }
            case PD_CTRL_GET_PPS_STATUS: {
                uint8_t buf[4]; build_ppssdb(eng, buf);
                (void)pd_prl_send_ext(prl, msg->sop, PD_EXT_PPS_STATUS, buf, 4u);
                return true;
            }
#endif
#if FASTCHG_ENABLE_PD_EXT_CAPS_INFO
            case PD_CTRL_GET_COUNTRY_CODES: {
                uint8_t buf[4];
                uint16_t cc = eng->cfg ? eng->cfg->country_code : ((uint16_t)'C' << 8 | (uint16_t)'N');
                /* USB PD 3.1 Table 6-61: Byte 0 = Number of Country Codes (1) */
                buf[0] = 1u; buf[1] = 0u; buf[2] = (uint8_t)(cc >> 8); buf[3] = (uint8_t)(cc & 0xFFu);
                (void)pd_prl_send_ext(prl, msg->sop, PD_EXT_COUNTRY_CODES, buf, 4u);
                return true;
            }
#endif
#if FASTCHG_ENABLE_PD_EXT_STATUS
            case PD_CTRL_GET_SRC_INFO: {
                uint32_t sido = build_sido(eng);
                (void)pd_prl_send_data(prl, msg->sop, PD_DATA_SRC_INFO, &sido, 1u);
                return true;
            }
#endif
#if FASTCHG_ENABLE_PD_EXT_CAPS_INFO
            case PD_CTRL_GET_REVISION: {
                uint32_t rmdo = pd_rmdo_make(3u, 3u, 1u, 0u);
                (void)pd_prl_send_data(prl, msg->sop, PD_DATA_REVISION, &rmdo, 1u);
                return true;
            }
#endif
            default: return false;
        }
    }

    if (!msg->is_extended && ndo > 0u) {
        switch (mtype) {
#if FASTCHG_ENABLE_PD_EXT_CAPS_INFO
            case PD_DATA_GET_COUNTRY_INFO: {
                uint8_t buf[20];
                uint16_t cc = (msg->data_len >= 4u) ? (uint16_t)(pd_le32_read(msg->data) >> 16) : 0u;
                uint8_t ilen = (eng->cfg && eng->cfg->country_info && eng->cfg->country_info_len <= 16u)
                                   ? eng->cfg->country_info_len : 2u;
                memset(buf, 0, sizeof(buf));
                buf[0] = (uint8_t)(cc >> 8); buf[1] = (uint8_t)(cc & 0xFFu);
                if (eng->cfg && eng->cfg->country_info && eng->cfg->country_info_len <= 16u) {
                    memcpy(&buf[4], eng->cfg->country_info, ilen);
                } else {
                    buf[4] = 0x01u;
                }
                (void)pd_prl_send_ext(prl, msg->sop, PD_EXT_COUNTRY_INFO, buf, (uint16_t)(4u + ilen));
                return true;
            }
#endif
#if FASTCHG_ENABLE_PD_EXT_STATUS
            case PD_DATA_SRC_INFO:
                if (msg->data_len >= 4u) {
                    uint32_t sido = pd_le32_read(msg->data);
                    if (((sido >> 31) & 1u) == 0u) { eng->peer_info.flags |= FASTCHG_PEER_SHARED_CAP; }
                    else { eng->peer_info.flags &= (uint8_t)(~FASTCHG_PEER_SHARED_CAP); }
                    eng->peer_info.reported_pdp_w = (uint8_t)((sido >> 16) & 0xFFu);
                    eng->peer_info.present_pdp_w = (uint8_t)((sido >> 8) & 0xFFu);
                    eng->peer_info.max_pdp_w = (uint8_t)(sido & 0xFFu);
                }
                return true;
#endif
#if FASTCHG_ENABLE_PD_EXT_CAPS_INFO
            case PD_DATA_REVISION:
                if (msg->data_len >= 4u) {
                    uint32_t rmdo = pd_le32_read(msg->data);
                    eng->peer_info.pd_rev_major = (uint8_t)((rmdo >> 28) & 0xFu);
                    eng->peer_info.pd_rev_minor = (uint8_t)((rmdo >> 24) & 0xFu);
                    eng->peer_info.pd_ver_major = (uint8_t)((rmdo >> 20) & 0xFu);
                    eng->peer_info.pd_ver_minor = (uint8_t)((rmdo >> 16) & 0xFu);
                }
                return true;
#endif
#if FASTCHG_ENABLE_PD_EXT_BATTERY
            case PD_DATA_BAT_STATUS:
                if (msg->data_len >= 4u) {
                    uint32_t bsdo = pd_le32_read(msg->data);
                    uint8_t info = (uint8_t)((bsdo >> 8) & 0xFFu);
                    uint8_t f = 0u;
                    eng->peer_bat[0].rem_cap_dwh = (uint16_t)(bsdo >> 16);
                    if (((info >> 1) & 1u) != 0u) {
                        f |= FASTCHG_BAT_PRESENT;
                        if (((info >> 2) & 3u) == 0u) { f |= FASTCHG_BAT_CHARGING; }
                        else if (((info >> 2) & 3u) == 1u) { f |= FASTCHG_BAT_DISCHARGING; }
                        else if (((info >> 2) & 3u) == 2u) { f |= FASTCHG_BAT_IDLE; }
                    }
                    eng->peer_bat[0].flags = f;
                }
                return true;
#endif
            case PD_DATA_ALERT:
                if (msg->data_len >= 4u) { eng->last_rx_ado = pd_le32_read(msg->data); }
                return true;
            default: return false;
        }
    }

    if (msg->is_extended) {
        switch (mtype) {
#if FASTCHG_ENABLE_PD_EXT_BATTERY
            case PD_EXT_GET_BAT_CAP: {
                uint8_t slot = (msg->data_len >= 1u) ? msg->data[0] : 0u;
                uint8_t buf[9]; build_bcdb(eng, slot, buf);
                (void)pd_prl_send_ext(prl, msg->sop, PD_EXT_BAT_CAP, buf, 9u);
                return true;
            }
            case PD_EXT_GET_BAT_STATUS: {
                uint8_t slot = (msg->data_len >= 1u) ? msg->data[0] : 0u;
                uint32_t bsdo = build_bsdo(eng, slot);
                (void)pd_prl_send_data(prl, msg->sop, PD_DATA_BAT_STATUS, &bsdo, 1u);
                return true;
            }
#endif
#if FASTCHG_ENABLE_PD_EXT_CAPS_INFO
            case PD_EXT_GET_MANUF_INFO: {
                uint8_t target = (msg->data_len >= 1u) ? msg->data[0] : 0u;
                uint8_t ref = (msg->data_len >= 2u) ? msg->data[1] : 0u;
                uint8_t buf[26];
                uint16_t mlen = build_midb(eng, target, ref, buf);
                (void)pd_prl_send_ext(prl, msg->sop, PD_EXT_MANUF_INFO, buf, mlen);
                return true;
            }
            case PD_EXT_SRC_CAP_EXT:
                if (msg->data_len >= 24u) {
                    eng->peer_info.vid = pd_le16_read(&msg->data[0]);
                    eng->peer_info.pid = pd_le16_read(&msg->data[2]);
                    eng->peer_info.xid = pd_le32_read(&msg->data[4]);
                    eng->peer_info.fw_rev = msg->data[8];
                    eng->peer_info.hw_rev = msg->data[9];
                    eng->peer_info.pdp_w = msg->data[23];
                    eng->peer_info.max_pdp_w = (msg->data_len >= 25u) ? msg->data[24] : msg->data[23];
                }
                return true;
            case PD_EXT_SNK_CAP_EXT:
                if (msg->data_len >= 21u) {
                    eng->peer_info.vid = pd_le16_read(&msg->data[0]);
                    eng->peer_info.pid = pd_le16_read(&msg->data[2]);
                    eng->peer_info.xid = pd_le32_read(&msg->data[4]);
                    eng->peer_info.fw_rev = msg->data[8];
                    eng->peer_info.hw_rev = msg->data[9];
                    eng->peer_info.max_pdp_w = msg->data[20];
                }
                return true;
#endif
#if FASTCHG_ENABLE_PD_EXT_STATUS
            case PD_EXT_STATUS:
                if (msg->data_len >= 5u) {
                    eng->peer_info.temp_deci_c = (int16_t)((int16_t)msg->data[0] * 10);
                    eng->peer_info.event_flags = msg->data[3];
                    eng->peer_info.temp_status = msg->data[4];
                }
                return true;
#endif
#if FASTCHG_ENABLE_PD_EXT_BATTERY
            case PD_EXT_BAT_CAP:
                if (msg->data_len >= 9u) {
                    eng->peer_bat[0].vid = pd_le16_read(&msg->data[0]);
                    eng->peer_bat[0].pid = pd_le16_read(&msg->data[2]);
                    eng->peer_bat[0].design_cap_dwh = pd_le16_read(&msg->data[4]);
                    eng->peer_bat[0].full_cap_dwh = pd_le16_read(&msg->data[6]);
                    eng->peer_bat[0].flags = ((msg->data[8] & 1u) == 0u) ? FASTCHG_BAT_PRESENT : 0u;
                }
                return true;
#endif
#if FASTCHG_ENABLE_PD_EXT_CAPS_INFO
            case PD_EXT_MANUF_INFO:
                if (msg->data_len >= 4u) {
                    uint16_t slen = (uint16_t)(msg->data_len - 4u);
                    if (slen >= sizeof(eng->peer_info.manufacturer)) {
                        slen = (uint16_t)(sizeof(eng->peer_info.manufacturer) - 1u);
                    }
                    eng->peer_info.vid = pd_le16_read(&msg->data[0]);
                    eng->peer_info.pid = pd_le16_read(&msg->data[2]);
                    memcpy(eng->peer_info.manufacturer, &msg->data[4], slen);
                    eng->peer_info.manufacturer[slen] = '\0';
                }
                return true;
#endif
#if FASTCHG_ENABLE_PD_EXT_STATUS
            case PD_EXT_PPS_STATUS:
                if (msg->data_len >= 4u) {
                    uint16_t rv = pd_le16_read(&msg->data[0]);
                    uint32_t mv32 = (uint32_t)rv * 20u;
                    eng->peer_info.pps_out_mv = (rv == 0xFFFFu) ? 0u : (uint16_t)((mv32 > 0xFFFFu) ? 0xFFFFu : mv32);
                    eng->peer_info.pps_out_ma = (msg->data[2] == 0xFFu) ? 0u : (uint16_t)((uint16_t)msg->data[2] * 50u);
                    eng->peer_info.pps_flags = msg->data[3];
                }
                return true;
#endif
#if FASTCHG_ENABLE_PD_EXT_CAPS_INFO
            case PD_EXT_COUNTRY_CODES:
                if (msg->data_len >= 4u) {
                    uint8_t n = (uint8_t)((msg->data_len - 2u) / 2u);
                    uint8_t i;
                    if (msg->data[0] < n) { n = msg->data[0]; }
                    if (n > 2u) { n = 2u; }
                    eng->peer_info.country_count = n;
                    for (i = 0; i < n; ++i) {
                        eng->peer_info.country_codes[i] =
                            ((uint16_t)msg->data[2u + i * 2u] << 8) | (uint16_t)msg->data[3u + i * 2u];
                    }
                }
                return true;
            case PD_EXT_COUNTRY_INFO:
                if (msg->data_len >= 4u) {
                    uint16_t ilen = (uint16_t)(msg->data_len - 4u);
                    if (ilen > sizeof(eng->peer_info.country_info)) {
                        ilen = sizeof(eng->peer_info.country_info);
                    }
                    memcpy(eng->peer_info.country_info, &msg->data[4], ilen);
                    eng->peer_info.country_info_len = (uint8_t)ilen;
                }
                return true;
#endif
#if FASTCHG_ENABLE_PD_EPR
            case PD_EXT_EPR_SNK_CAP:
                return true;
            case PD_EXT_EPR_SRC_CAP: {
                uint8_t cnt = (uint8_t)(msg->data_len / 4u);
                uint8_t i;
                if (cnt > FASTCHG_MAX_PDOS) { cnt = FASTCHG_MAX_PDOS; }
                if (peer_epr_pdos_out && peer_epr_cnt_io) {
                    *peer_epr_cnt_io = cnt;
                    for (i = 0; i < cnt; ++i) {
                        pd_decode_pdo((uint8_t)(i + 1u), pd_le32_read(&msg->data[(uint16_t)i * 4u]),
                                      &peer_epr_pdos_out[i]);
                    }
                }
                return true;
            }
            case PD_EXT_EXTENDED_CTRL:
                if (msg->data_len >= 2u) {
                    uint8_t ec_type = msg->data[0];
                    if (ec_type == PD_ECDB_EPR_KEEPALIVE_ACK) {
                        return true;
                    }
                    if (ec_type == PD_ECDB_EPR_KEEPALIVE) {
                        if (prl->prole != FASTCHG_ROLE_SOURCE) {
                            (void)pd_prl_send_ctrl(prl, msg->sop, PD_CTRL_NOT_SUPPORTED);
                            return true;
                        }
                        {
                            uint8_t ack[2] = { PD_ECDB_EPR_KEEPALIVE_ACK, 0u };
                            (void)pd_prl_send_ext(prl, msg->sop, PD_EXT_EXTENDED_CTRL, ack, 2u);
                        }
                        return true;
                    }
                    if (ec_type == PD_ECDB_EPR_GET_SRC_CAP) {
                        /* Source role is handled in pd_pe.c; Sink role replies Not_Supported */
                        (void)pd_prl_send_ctrl(prl, msg->sop, PD_CTRL_NOT_SUPPORTED);
                        return true;
                    }
                }
                return false;
#endif
#if FASTCHG_ENABLE_PD_EXT_VDEDB
            case PD_EXT_VDEDB:
                if (msg->data_len >= 4u) {
                    uint32_t vhdr = pd_le32_read(msg->data);
                    uint16_t plen = (uint16_t)(msg->data_len - 4u);
                    /* Zero-copy reuse of prl->ext_buf[4..] (saves 260B RAM) */
                    eng->last_vdedb_hdr = vhdr;
                    eng->last_vdedb_len = plen;
                    eng->last_vdedb_ptr = (prl->chunk_state == PRL_CHUNK_IDLE) ? &prl->ext_buf[4] : NULL;
                    if (eng->bms && eng->bms->on_vdedb_rx) {
                        (void)eng->bms->on_vdedb_rx(eng->bms->ctx, vhdr, &msg->data[4], plen);
                    }
                    if (eng->bms && eng->bms->get_vdedb_payload && ((vhdr & 1u) != 0u)) {
                        uint8_t resp[FASTCHG_EXT_BUF_SIZE];
                        uint16_t rlen = 0u;
                        pd_le32_write(resp, vhdr & ~1u);
                        if (eng->bms->get_vdedb_payload(eng->bms->ctx, vhdr, &resp[4],
                                                        (uint16_t)(FASTCHG_EXT_BUF_SIZE - 4u),
                                                        &rlen) == FASTCHG_OK) {
                            if (rlen > FASTCHG_EXT_BUF_SIZE - 4u) { rlen = (uint16_t)(FASTCHG_EXT_BUF_SIZE - 4u); }
                            eng->last_vdedb_ptr = NULL; eng->last_vdedb_len = 0u;
                            (void)pd_prl_send_ext(prl, msg->sop, PD_EXT_VDEDB, resp, (uint16_t)(4u + rlen));
                        }
                    }
                }
                return true;
#endif
#if FASTCHG_ENABLE_PD_EXT_SEC_FW
            case PD_EXT_SECURITY_REQ:
                if (eng->cfg && eng->cfg->on_security_msg) {
                    uint8_t resp[FASTCHG_EXT_BUF_SIZE];
                    uint16_t rlen = 0u;
                    if (eng->cfg->on_security_msg(eng->cfg->ctx, msg->data, msg->data_len,
                                                  resp, FASTCHG_EXT_BUF_SIZE, &rlen) == FASTCHG_OK) {
                        if (rlen > FASTCHG_EXT_BUF_SIZE) { rlen = FASTCHG_EXT_BUF_SIZE; }
                        (void)pd_prl_send_ext(prl, msg->sop, PD_EXT_SECURITY_RESP, resp, rlen);
                    } else {
                        (void)pd_prl_send_ctrl(prl, msg->sop, PD_CTRL_NOT_SUPPORTED);
                    }
                } else {
                    (void)pd_prl_send_ctrl(prl, msg->sop, PD_CTRL_NOT_SUPPORTED);
                }
                return true;
            case PD_EXT_SECURITY_RESP:
                if (eng->cfg && eng->cfg->on_security_msg) {
                    uint16_t rlen = 0u;
                    (void)eng->cfg->on_security_msg(eng->cfg->ctx, msg->data, msg->data_len, NULL, 0u, &rlen);
                }
                return true;
            case PD_EXT_FW_UPDATE_REQ:
                if (eng->cfg && eng->cfg->on_fw_update_msg) {
                    uint8_t resp[FASTCHG_EXT_BUF_SIZE];
                    uint16_t rlen = 0u;
                    if (eng->cfg->on_fw_update_msg(eng->cfg->ctx, msg->data, msg->data_len,
                                                   resp, FASTCHG_EXT_BUF_SIZE, &rlen) == FASTCHG_OK) {
                        if (rlen > FASTCHG_EXT_BUF_SIZE) { rlen = FASTCHG_EXT_BUF_SIZE; }
                        (void)pd_prl_send_ext(prl, msg->sop, PD_EXT_FW_UPDATE_RESP, resp, rlen);
                    } else {
                        (void)pd_prl_send_ctrl(prl, msg->sop, PD_CTRL_NOT_SUPPORTED);
                    }
                } else {
                    (void)pd_prl_send_ctrl(prl, msg->sop, PD_CTRL_NOT_SUPPORTED);
                }
                return true;
            case PD_EXT_FW_UPDATE_RESP:
                if (eng->cfg && eng->cfg->on_fw_update_msg) {
                    uint16_t rlen = 0u;
                    (void)eng->cfg->on_fw_update_msg(eng->cfg->ctx, msg->data, msg->data_len, NULL, 0u, &rlen);
                }
                return true;
#endif
            default: return false;
        }
    }
#endif
    return false;
}

fastchg_err_t pd_ext_send_alert(pd_ext_engine_t *eng, pd_prl_t *prl,
                                uint32_t ado_type_bits, uint8_t fixed_bat_mask, uint8_t hotswap_mask) {
    uint32_t ado;
    if (!eng || !prl) { return FASTCHG_ERR_INVALID_ARG; }
    ado = (ado_type_bits & 0xFF000000u) |
          ((uint32_t)(fixed_bat_mask & 0x0Fu) << 20) |
          ((uint32_t)(hotswap_mask & 0x0Fu) << 16);
    return pd_prl_send_data(prl, FASTCHG_SOP, PD_DATA_ALERT, &ado, 1u);
}

#if FASTCHG_ENABLE_PD_EXT_MSGS
fastchg_err_t pd_ext_req_scedb(pd_prl_t *prl) { return pd_prl_send_ctrl(prl, FASTCHG_SOP, PD_CTRL_GET_SRC_CAP_EXT); }
fastchg_err_t pd_ext_req_skedb(pd_prl_t *prl) { return pd_prl_send_ctrl(prl, FASTCHG_SOP, PD_CTRL_GET_SNK_CAP_EXT); }
fastchg_err_t pd_ext_req_status(pd_prl_t *prl) { return pd_prl_send_ctrl(prl, FASTCHG_SOP, PD_CTRL_GET_STATUS); }
fastchg_err_t pd_ext_req_bat_cap(pd_prl_t *prl, uint8_t bat_ref) { return pd_prl_send_ext(prl, FASTCHG_SOP, PD_EXT_GET_BAT_CAP, &bat_ref, 1u); }
fastchg_err_t pd_ext_req_bat_status(pd_prl_t *prl, uint8_t bat_ref) { return pd_prl_send_ext(prl, FASTCHG_SOP, PD_EXT_GET_BAT_STATUS, &bat_ref, 1u); }
fastchg_err_t pd_ext_req_manuf_info(pd_prl_t *prl, fastchg_sop_t sop, uint8_t target, uint8_t ref) {
    uint8_t p[2] = { target, ref };
    return pd_prl_send_ext(prl, sop, PD_EXT_GET_MANUF_INFO, p, 2u);
}
fastchg_err_t pd_ext_req_pps_status(pd_prl_t *prl) { return pd_prl_send_ctrl(prl, FASTCHG_SOP, PD_CTRL_GET_PPS_STATUS); }
fastchg_err_t pd_ext_req_country_codes(pd_prl_t *prl) { return pd_prl_send_ctrl(prl, FASTCHG_SOP, PD_CTRL_GET_COUNTRY_CODES); }
fastchg_err_t pd_ext_req_country_info(pd_prl_t *prl, uint16_t country_code) {
    uint32_t ccdo = ((uint32_t)country_code << 16);
    return pd_prl_send_data(prl, FASTCHG_SOP, PD_DATA_GET_COUNTRY_INFO, &ccdo, 1u);
}
fastchg_err_t pd_ext_req_source_info(pd_prl_t *prl) { return pd_prl_send_ctrl(prl, FASTCHG_SOP, PD_CTRL_GET_SRC_INFO); }
fastchg_err_t pd_ext_req_revision(pd_prl_t *prl, fastchg_sop_t sop) { return pd_prl_send_ctrl(prl, sop, PD_CTRL_GET_REVISION); }
fastchg_err_t pd_ext_send_vdedb(pd_prl_t *prl, uint32_t vdm_hdr, const uint8_t *payload, uint16_t len) {
    uint8_t buf[FASTCHG_EXT_BUF_SIZE];
    if (len > FASTCHG_EXT_BUF_SIZE - 4u || (len > 0u && !payload)) { return FASTCHG_ERR_INVALID_ARG; }
    pd_le32_write(buf, vdm_hdr);
    if (len > 0u) { memcpy(&buf[4], payload, len); }
    return pd_prl_send_ext(prl, FASTCHG_SOP, PD_EXT_VDEDB, buf, (uint16_t)(4u + len));
}
fastchg_err_t pd_ext_send_security_req(pd_prl_t *prl, const uint8_t *data, uint16_t len) {
    return pd_prl_send_ext(prl, FASTCHG_SOP, PD_EXT_SECURITY_REQ, data, len);
}
fastchg_err_t pd_ext_send_fw_update_req(pd_prl_t *prl, const uint8_t *data, uint16_t len) {
    return pd_prl_send_ext(prl, FASTCHG_SOP, PD_EXT_FW_UPDATE_REQ, data, len);
}
#endif

#else
typedef int fastchg_pd_ext_disabled_t;
#endif
