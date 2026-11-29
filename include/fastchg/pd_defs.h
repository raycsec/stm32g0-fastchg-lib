#ifndef FASTCHG_PD_DEFS_H
#define FASTCHG_PD_DEFS_H

#include <stdint.h>
#include "fastchg/types.h"

/* Spec Revisions (Header bits 7:6) */
#define PD_SPEC_REV_2_0 1u
#define PD_SPEC_REV_3_X 2u

/* Control Message Types (Table 6.5, USB PD 3.2/3.3) */
#define PD_CTRL_GOODCRC             0x01u
#define PD_CTRL_GOTOMIN             0x02u
#define PD_CTRL_ACCEPT              0x03u
#define PD_CTRL_REJECT              0x04u
#define PD_CTRL_PING                0x05u
#define PD_CTRL_PS_RDY              0x06u
#define PD_CTRL_GET_SRC_CAP         0x07u
#define PD_CTRL_GET_SNK_CAP         0x08u
#define PD_CTRL_DR_SWAP             0x09u
#define PD_CTRL_PR_SWAP             0x0Au
#define PD_CTRL_VCONN_SWAP          0x0Bu
#define PD_CTRL_WAIT                0x0Cu
#define PD_CTRL_SOFT_RESET          0x0Du
#define PD_CTRL_DATA_RESET          0x0Eu
#define PD_CTRL_DATA_RESET_COMPLETE 0x0Fu
#define PD_CTRL_NOT_SUPPORTED       0x10u
#define PD_CTRL_GET_SRC_CAP_EXT     0x11u
#define PD_CTRL_GET_STATUS          0x12u
#define PD_CTRL_FR_SWAP             0x13u
#define PD_CTRL_GET_PPS_STATUS      0x14u
#define PD_CTRL_GET_COUNTRY_CODES   0x15u
#define PD_CTRL_GET_SNK_CAP_EXT     0x16u
#define PD_CTRL_GET_SRC_INFO        0x17u
#define PD_CTRL_GET_REVISION        0x18u

/* Data Message Types (Table 6.6) */
#define PD_DATA_SRC_CAP             0x01u
#define PD_DATA_REQUEST             0x02u
#define PD_DATA_BIST                0x03u
#define PD_DATA_SNK_CAP             0x04u
#define PD_DATA_BAT_STATUS          0x05u
#define PD_DATA_ALERT               0x06u
#define PD_DATA_GET_COUNTRY_INFO    0x07u
#define PD_DATA_ENTER_USB           0x08u
#define PD_DATA_EPR_REQUEST         0x09u
#define PD_DATA_EPR_MODE            0x0Au
#define PD_DATA_SRC_INFO            0x0Bu
#define PD_DATA_REVISION            0x0Cu
#define PD_DATA_VDM                 0x0Fu

/* Extended Message Types (Table 6.7) */
#define PD_EXT_SRC_CAP_EXT          0x01u
#define PD_EXT_STATUS               0x02u
#define PD_EXT_GET_BAT_CAP          0x03u
#define PD_EXT_GET_BAT_STATUS       0x04u
#define PD_EXT_BAT_CAP              0x05u
#define PD_EXT_GET_MANUF_INFO       0x06u
#define PD_EXT_MANUF_INFO           0x07u
#define PD_EXT_SECURITY_REQ         0x08u
#define PD_EXT_SECURITY_RESP        0x09u
#define PD_EXT_FW_UPDATE_REQ        0x0Au
#define PD_EXT_FW_UPDATE_RESP       0x0Bu
#define PD_EXT_PPS_STATUS           0x0Cu
#define PD_EXT_COUNTRY_CODES        0x0Du
#define PD_EXT_COUNTRY_INFO         0x0Eu
#define PD_EXT_SNK_CAP_EXT          0x0Fu
#define PD_EXT_EXTENDED_CTRL        0x10u
#define PD_EXT_EPR_SRC_CAP          0x11u
#define PD_EXT_EPR_SNK_CAP          0x12u
#define PD_EXT_VDEDB                0x1Eu

#define PD_ECDB_EPR_GET_SRC_CAP     0x03u
#define PD_ECDB_EPR_GET_SNK_CAP     0x04u
#define PD_ECDB_EPR_KEEPALIVE       0x05u
#define PD_ECDB_EPR_KEEPALIVE_ACK   0x06u

#define PD_EPRM_ACTION_ENTER        0x01u
#define PD_EPRM_ACTION_ENTER_ACK    0x02u
#define PD_EPRM_ACTION_ENTER_OK     0x03u
#define PD_EPRM_ACTION_ENTER_FAIL   0x04u
#define PD_EPRM_ACTION_EXIT         0x05u

#define PD_SID_USB_PD               0xFF00u
#define PD_SVID_XIAOMI              0x2717u
#define PD_VDM_CMD_DISCOVER_ID      0x01u
#define PD_VDM_CMD_DISCOVER_SVIDS   0x02u
#define PD_VDM_CMD_DISCOVER_MODES   0x03u
#define PD_VDM_CMD_ENTER_MODE       0x04u
#define PD_VDM_CMD_EXIT_MODE        0x05u
#define PD_VDM_CMD_ATTENTION        0x06u
#define PD_VDM_CMDTYPE_REQ          0x00u
#define PD_VDM_CMDTYPE_ACK          0x01u
#define PD_VDM_CMDTYPE_NAK          0x02u
#define PD_VDM_CMDTYPE_BUSY         0x03u

#define PD_ADO_BAT_STATUS_CHANGE    (1u << 25)
#define PD_ADO_OCP                  (1u << 26)
#define PD_ADO_OTP                  (1u << 27)
#define PD_ADO_OP_COND_CHANGE       (1u << 28)
#define PD_ADO_SRC_INPUT_CHANGE     (1u << 29)
#define PD_ADO_OVP                  (1u << 30)
#define PD_ADO_EXT_ALERT            (1u << 31)

#define PD_T_RECEIVE_MS             1u
#define PD_T_SENDER_RESPONSE_MS     28u
#define PD_T_SINK_WAIT_CAP_MS       450u
#define PD_T_PS_TRANSITION_MS       500u
#define PD_T_PPS_REQUEST_MS         6000u
#define PD_T_EPR_KEEPALIVE_MS       300u
#define PD_T_SAFE0V_MS              275u
#define PD_T_CHUNK_RESP_MS          25u
#define PD_T_CC_DEBOUNCE_MS         120u
#define PD_T_PD_DEBOUNCE_MS         15u
#define PD_T_SRC_ATTACH_DEB_MS      100u
#define PD_T_PPS_TIMEOUT_MS         15000u
#define PD_T_EPR_SRC_TIMEOUT_MS     750u
#define PD_MAX_CHUNK_BYTES          26u

static inline uint16_t pd_hdr_make(uint8_t type, uint8_t drole, uint8_t rev,
                                   uint8_t prole, uint8_t msg_id, uint8_t ndo, uint8_t ext) {
    return (uint16_t)(((uint16_t)(ext & 1u) << 15) | ((uint16_t)(ndo & 7u) << 12) |
                      ((uint16_t)(msg_id & 7u) << 9) | ((uint16_t)(prole & 1u) << 8) |
                      ((uint16_t)(rev & 3u) << 6) | ((uint16_t)(drole & 1u) << 5) |
                      ((uint16_t)(type & 0x1Fu)));
}
static inline uint8_t pd_hdr_type(uint16_t h)   { return (uint8_t)(h & 0x1Fu); }
static inline uint8_t pd_hdr_drole(uint16_t h)  { return (uint8_t)((h >> 5) & 1u); }
static inline uint8_t pd_hdr_rev(uint16_t h)    { return (uint8_t)((h >> 6) & 3u); }
static inline uint8_t pd_hdr_prole(uint16_t h)  { return (uint8_t)((h >> 8) & 1u); }
static inline uint8_t pd_hdr_msgid(uint16_t h)  { return (uint8_t)((h >> 9) & 7u); }
static inline uint8_t pd_hdr_ndo(uint16_t h)    { return (uint8_t)((h >> 12) & 7u); }
static inline uint8_t pd_hdr_ext(uint16_t h)    { return (uint8_t)((h >> 15) & 1u); }

static inline uint16_t pd_exthdr_make(uint8_t chunked, uint8_t chunk_num, uint8_t req_chunk, uint16_t data_size) {
    return (uint16_t)(((uint16_t)(chunked & 1u) << 15) | ((uint16_t)(chunk_num & 0x0Fu) << 11) |
                      ((uint16_t)(req_chunk & 1u) << 10) | (data_size & 0x01FFu));
}
static inline uint8_t  pd_exthdr_chunked(uint16_t eh)   { return (uint8_t)((eh >> 15) & 1u); }
static inline uint8_t  pd_exthdr_chunk_num(uint16_t eh) { return (uint8_t)((eh >> 11) & 0x0Fu); }
static inline uint8_t  pd_exthdr_req_chunk(uint16_t eh) { return (uint8_t)((eh >> 10) & 1u); }
static inline uint16_t pd_exthdr_data_size(uint16_t eh) { return (uint16_t)(eh & 0x01FFu); }

/* All 6 PDO/APDO Builders (USB PD 2.0 - 3.3) */
static inline uint32_t pd_pdo_fixed(uint32_t mv, uint32_t ma, uint32_t flags) {
    return (flags & 0x3FF00000u) | (((mv / 50u) & 0x3FFu) << 10) | ((ma / 10u) & 0x3FFu);
}
static inline uint32_t pd_pdo_battery(uint32_t min_mv, uint32_t max_mv, uint32_t max_mw) {
    return (1u << 30) | (((max_mv / 50u) & 0x3FFu) << 20) | (((min_mv / 50u) & 0x3FFu) << 10) | ((max_mw / 250u) & 0x3FFu);
}
static inline uint32_t pd_pdo_variable(uint32_t min_mv, uint32_t max_mv, uint32_t max_ma) {
    return (2u << 30) | (((max_mv / 50u) & 0x3FFu) << 20) | (((min_mv / 50u) & 0x3FFu) << 10) | ((max_ma / 10u) & 0x3FFu);
}
static inline uint32_t pd_pdo_spr_pps(uint32_t min_mv, uint32_t max_mv, uint32_t max_ma, bool pwr_lim) {
    return (3u << 30) | (pwr_lim ? (1u << 27) : 0u) | (((max_mv / 100u) & 0xFFu) << 17) |
           (((min_mv / 100u) & 0xFFu) << 8) | ((max_ma / 50u) & 0x7Fu);
}
static inline uint32_t pd_pdo_epr_avs(uint32_t min_mv, uint32_t max_mv, uint8_t pdp_w) {
    return (3u << 30) | (1u << 28) | (((max_mv / 100u) & 0x1FFu) << 17) |
           (((min_mv / 100u) & 0xFFu) << 8) | (uint32_t)pdp_w;
}
static inline uint32_t pd_pdo_spr_avs(uint32_t ma_9_15v, uint32_t ma_15_20v) {
    return (3u << 30) | (2u << 28) | (((ma_9_15v / 10u) & 0x3FFu) << 10) | ((ma_15_20v / 10u) & 0x3FFu);
}

/* All RDO Builders (Fixed/Variable, Battery, PPS, AVS) */
static inline uint32_t pd_rdo_fixed(uint8_t pos, uint32_t op_ma, uint32_t max_ma, bool epr_cap) {
    return ((uint32_t)(pos & 0x0Fu) << 28) | (1u << 25) | (1u << 24) |
           (epr_cap ? (1u << 22) : 0u) | (((op_ma / 10u) & 0x3FFu) << 10) | ((max_ma / 10u) & 0x3FFu);
}
static inline uint32_t pd_rdo_battery(uint8_t pos, uint32_t op_mw, uint32_t max_mw, bool epr_cap) {
    return ((uint32_t)(pos & 0x0Fu) << 28) | (1u << 25) | (1u << 24) |
           (epr_cap ? (1u << 22) : 0u) | (((op_mw / 250u) & 0x3FFu) << 10) | ((max_mw / 250u) & 0x3FFu);
}
static inline uint32_t pd_rdo_pps(uint8_t pos, uint32_t mv, uint32_t ma, bool epr_cap) {
    return ((uint32_t)(pos & 0x0Fu) << 28) | (1u << 25) | (1u << 24) |
           (epr_cap ? (1u << 22) : 0u) | (((mv / 20u) & 0xFFFu) << 9) | ((ma / 50u) & 0x7Fu);
}
static inline uint32_t pd_rdo_avs(uint8_t pos, uint32_t mv, uint32_t ma, bool epr_cap) {
    uint32_t v25 = ((mv / 100u) * 4u) & 0xFFCu;
    return ((uint32_t)(pos & 0x0Fu) << 28) | (1u << 25) | (1u << 24) |
           (epr_cap ? (1u << 22) : 0u) | (v25 << 9) | ((ma / 50u) & 0x7Fu);
}

static inline uint32_t pd_rmdo_make(uint8_t rev_maj, uint8_t rev_min, uint8_t ver_maj, uint8_t ver_min) {
    return ((uint32_t)(rev_maj & 0xFu) << 28) | ((uint32_t)(rev_min & 0xFu) << 24) |
           ((uint32_t)(ver_maj & 0xFu) << 20) | ((uint32_t)(ver_min & 0xFu) << 16);
}
static inline uint32_t pd_svdm_hdr(uint16_t svid, uint8_t ver_maj, uint8_t obj_pos, uint8_t cmd_type, uint8_t cmd) {
    return ((uint32_t)svid << 16) | (1u << 15) | ((uint32_t)(ver_maj & 3u) << 13) |
           ((uint32_t)(obj_pos & 7u) << 8) | ((uint32_t)(cmd_type & 3u) << 6) | ((uint32_t)(cmd & 0x1Fu));
}

static inline uint16_t pd_le16_read(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
static inline void pd_le16_write(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v & 0xFFu); p[1] = (uint8_t)((v >> 8) & 0xFFu); }
static inline uint32_t pd_le32_read(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline void pd_le32_write(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu); p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu); p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

void pd_decode_pdo(uint8_t pos, uint32_t raw, fastchg_pdo_info_t *out);

#endif
