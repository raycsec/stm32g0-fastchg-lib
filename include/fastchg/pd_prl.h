#ifndef FASTCHG_PD_PRL_H
#define FASTCHG_PD_PRL_H

#include <stdint.h>
#include <stdbool.h>
#include "fastchg/types.h"
#include "fastchg/hal_ops.h"
#include "fastchg/pd_defs.h"

typedef struct {
    fastchg_sop_t sop;
    uint16_t header;
    bool is_extended;
    uint16_t data_len;
    const uint8_t *data;
} pd_prl_msg_t;

typedef void (*pd_prl_rx_cb_t)(void *owner, const pd_prl_msg_t *msg);
typedef void (*pd_prl_event_cb_t)(void *owner, fastchg_err_t status, bool hard_reset);
/* Zero-copy wire telemetry tap for upper-layer TX/RX frame observation */
typedef void (*pd_prl_wire_tap_t)(void *user_ctx, bool is_tx, fastchg_sop_t sop,
                                  uint16_t hdr, const uint8_t *raw, uint16_t len);

typedef enum {
    PRL_CHUNK_IDLE = 0,
    PRL_CHUNK_TX_WAIT_REQ = 1,
    PRL_CHUNK_RX_WAIT_CHUNK = 2
} pd_prl_chunk_state_t;

typedef struct {
    const fastchg_ucpd_hal_t *ucpd;
    const fastchg_time_ops_t *time_ops;

    uint8_t tx_msg_id[3];
    int8_t  rx_last_id[3];
    uint8_t spec_rev;
    fastchg_power_role_t prole;
    fastchg_data_role_t drole;

    volatile bool tx_in_flight;
    volatile bool waiting_goodcrc;
    uint8_t tx_retry_cnt;
    uint8_t tx_max_retries;
    uint32_t tx_deadline_ms;
    fastchg_sop_t tx_last_sop;
    uint16_t tx_last_len;
    uint8_t tx_raw_buf[FASTCHG_PD_MAX_RAW_LEN];

    pd_prl_chunk_state_t chunk_state;
    fastchg_sop_t chunk_sop;
    uint8_t chunk_msg_type;
    uint8_t chunk_num_cur;
    uint16_t chunk_total_len;
    uint16_t chunk_offset;
    uint32_t chunk_deadline_ms;
    bool chunk_tx_pending;
    uint8_t chunk_tx_pending_num;
    bool chunk_rx_req_pending;
    uint8_t chunk_rx_req_num;
    uint8_t ext_buf[FASTCHG_EXT_BUF_SIZE];

    pd_prl_rx_cb_t rx_cb;
    pd_prl_event_cb_t evt_cb;
    void *cb_owner;

    pd_prl_wire_tap_t wire_tap;
    void *wire_tap_ctx;

    uint32_t stat_tx_ok;
    uint32_t stat_tx_retry;
    uint32_t stat_rx_ok;
    uint32_t stat_rx_err;
} pd_prl_t;

void pd_prl_init(pd_prl_t *prl, const fastchg_ucpd_hal_t *ucpd,
                 const fastchg_time_ops_t *time_ops,
                 pd_prl_rx_cb_t rx_cb, pd_prl_event_cb_t evt_cb, void *owner);
void pd_prl_reset(pd_prl_t *prl);
void pd_prl_set_roles(pd_prl_t *prl, fastchg_power_role_t prole,
                      fastchg_data_role_t drole, uint8_t spec_rev);
void pd_prl_set_wire_tap(pd_prl_t *prl, pd_prl_wire_tap_t tap, void *user_ctx);

fastchg_err_t pd_prl_send_ctrl(pd_prl_t *prl, fastchg_sop_t sop, uint8_t ctrl_type);
fastchg_err_t pd_prl_send_data(pd_prl_t *prl, fastchg_sop_t sop, uint8_t data_type,
                               const uint32_t *objs, uint8_t ndo);
fastchg_err_t pd_prl_send_ext(pd_prl_t *prl, fastchg_sop_t sop, uint8_t ext_type,
                              const uint8_t *payload, uint16_t len);
fastchg_err_t pd_prl_send_hard_reset(pd_prl_t *prl);
fastchg_err_t pd_prl_send_cable_reset(pd_prl_t *prl);

void pd_prl_on_phy_rx(pd_prl_t *prl, fastchg_sop_t sop, const uint8_t *raw, uint16_t len);
void pd_prl_on_phy_hard_reset(pd_prl_t *prl);
void pd_prl_on_phy_tx_done(pd_prl_t *prl, fastchg_err_t err);
void pd_prl_tick(pd_prl_t *prl, uint32_t now_ms);

#endif
