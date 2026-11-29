#ifndef FASTCHG_TRACE_H
#define FASTCHG_TRACE_H

#include <stdint.h>
#include "fastchg/config.h"
#include "fastchg/types.h"

typedef enum {
    FASTCHG_TRACE_STATE = 0,
    FASTCHG_TRACE_MSG = 1,
    FASTCHG_TRACE_CONTRACT = 2,
    FASTCHG_TRACE_ERR = 3
} fastchg_trace_kind_t;

typedef struct {
    uint32_t timestamp_ms;
    uint16_t mv;
    uint16_t ma;
    uint8_t  kind;     /* fastchg_trace_kind_t */
    uint8_t  sop;
    uint8_t  msg_or_state;
    int8_t   err;      /* fastchg_err_t */
} fastchg_trace_event_t;

typedef void (*fastchg_trace_cb_t)(void *user_ctx, const fastchg_trace_event_t *ev);

#if FASTCHG_ENABLE_TRACE
#define FASTCHG_TRACE_EMIT(ctx, ts, k, s, id, v, i, e) do { \
    if ((ctx) && (ctx)->trace_cb) { \
        fastchg_trace_event_t _tev; \
        _tev.timestamp_ms = (ts); _tev.mv = (uint16_t)(v); _tev.ma = (uint16_t)(i); \
        _tev.kind = (uint8_t)(k); _tev.sop = (uint8_t)(s); \
        _tev.msg_or_state = (uint8_t)(id); _tev.err = (int8_t)(e); \
        (ctx)->trace_cb((ctx)->trace_ctx, &_tev); \
    } \
} while (0)
#else
#define FASTCHG_TRACE_EMIT(ctx, ts, k, s, id, v, i, e) ((void)0)
#endif

#endif
